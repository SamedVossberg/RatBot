#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_system.h>
#include <Wire.h>
#include <Dynamixel2Arduino.h>
#include <MAX17043.h>
#include <Adafruit_BNO08x.h>

// Q8bot-specific Modules
#include "q8Dynamixel.h"
#include "legProbe.h"
#include "imuLink.h"
#include "userParams.h"
#include "systemParams.h"
#include "pinMapping.h"
#include "macStorage.h"

// Initialize global objects
esp_now_peer_info_t peerInfo;
HardwareSerial          ser(0);
Dynamixel2Arduino       q8dxl(ser, DXL_DIR_PIN);
q8Dynamixel             q8(q8dxl);
LegProbe::Prober<Dynamixel2Arduino> prober(q8dxl);
bool started = false;  // Track robot start state
macStorage storage;
Adafruit_BNO08x         bno;

// FreeRTOS Handles
QueueHandle_t rxQueue = NULL;
QueueHandle_t probeQueue = NULL;
struct ProbeRequest { float excursion[8]; int32_t pwm; bool head; };
QueueHandle_t debugQueue = NULL;
EventGroupHandle_t eventGroup = NULL;
// Wire is shared by the fuel gauge (espnowRxTask) and the IMU (imuTask).
SemaphoreHandle_t i2cMutex = NULL;

// IMU: the sample is written and read only in imuTask (the SH-2 callback runs
// inside sh2_service there). The stream settings come from espnowRxTask.
ImuLink::Sample imuSample;
uint32_t imuEvents = 0;
volatile uint16_t imuStreamHz = 0;
volatile uint32_t imuStreamUntil = 0;
volatile bool imuPrint = false;

// After a restart the robot tells the controller once why it started (tag
// TAG_BOOT: esp_reset_reason(), uptime ms), on the first message it receives,
// so the GUI learns that a motion was cut off. The jumps' push can make the
// supply collapse and the board restart.
constexpr uint16_t TAG_BOOT = 61006;    // after ImuLink::TAG_IMU
bool bootReported = false;

void reportBootOnce() {
  if (bootReported) return;
  bootReported = true;
  DataMessage boot;                     // its own buffer: replies use myMsg
  boot.id = 0;
  memset(boot.data, 0, sizeof(boot.data));
  uint32_t up = millis();
  boot.data[0] = TAG_BOOT;
  boot.data[1] = static_cast<uint16_t>(esp_reset_reason());
  boot.data[2] = up & 0xffff;
  boot.data[3] = up >> 16;
  esp_now_send(clientMac, (uint8_t*)&boot, sizeof(boot));
}

// Robot State
volatile RobotState robotState = STATE_UNPAIRED;


// ============================================================================
// Helper Functions
// ============================================================================
void queuePrint(SerialMsgType type, const char* format, ...) {
  SerialMessage msg;
  msg.type = type;
  va_list args;
  va_start(args, format);
  vsnprintf(msg.text, sizeof(msg.text), format, args);
  va_end(args);
  xQueueSend(debugQueue, &msg, 0);  // Non-blocking
}

bool addPeer(const uint8_t* mac) {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = chan;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

void unpair() {
  queuePrint(MSG_INFO, "[HEARTBEAT] Connection lost - returning to pairing mode\n");

  esp_now_del_peer(clientMac);
  storage.clearPeerMAC();
  queuePrint(MSG_DEBUG, "[STORAGE] Cleared controller MAC from EEPROM\n");
  memset(clientMac, 0, sizeof(clientMac));
  paired = false;
  started = false;

  // Update robot state and event group
  robotState = STATE_UNPAIRED;
  xEventGroupClearBits(eventGroup, EVENT_PAIRED | EVENT_STARTED);
  xEventGroupSetBits(eventGroup, EVENT_UNPAIRED);
}

void displayReading()
{
  // MAX17043 Demo code. Used once and good for debugging
  Serial.println("Device Reading:");
  // Serial.print("Address:       0x"); Serial.println(FuelGauge.address(), HEX);
  // Serial.print("Version:       "); Serial.println(FuelGauge.version());
  // Serial.print("ADC:           "); Serial.println(FuelGauge.adc());
  Serial.print("Voltage:       "); Serial.print(FuelGauge.voltage()); Serial.println(" mV");
  Serial.print("Percent:       "); Serial.print(FuelGauge.percent()); Serial.println("%");
  // Serial.print("Is Sleeping:   "); Serial.println(FuelGauge.isSleeping() ? "Yes" : "No");
  // Serial.print("Alert:         "); Serial.println(FuelGauge.alertIsActive() ? "Yes" : "No");
  // Serial.print("Threshold:     "); Serial.print(FuelGauge.getThreshold()); Serial.println("%");
  // Serial.print("Compensation:  0x"); Serial.println(FuelGauge.compensation(), HEX);
  Serial.println();
}

// SH-2 sensor callback; runs inside sh2_service(), so only in imuTask.
void onImuEvent(void* cookie, sh2_SensorEvent_t* event) {
  sh2_SensorValue_t value;
  if (sh2_decodeSensorEvent(&value, event) != SH2_OK) return;
  switch (value.sensorId) {
    case SH2_GAME_ROTATION_VECTOR:
      imuSample.quat[0] = value.un.gameRotationVector.real;
      imuSample.quat[1] = value.un.gameRotationVector.i;
      imuSample.quat[2] = value.un.gameRotationVector.j;
      imuSample.quat[3] = value.un.gameRotationVector.k;
      imuSample.accuracy = value.status & 0x03;
      imuSample.quatMs = millis();
      break;
    case SH2_GYROSCOPE_CALIBRATED:
      imuSample.gyro[0] = value.un.gyroscope.x;
      imuSample.gyro[1] = value.un.gyroscope.y;
      imuSample.gyro[2] = value.un.gyroscope.z;
      break;
    case SH2_ACCELEROMETER:
      imuSample.accel[0] = value.un.accelerometer.x;
      imuSample.accel[1] = value.un.accelerometer.y;
      imuSample.accel[2] = value.un.accelerometer.z;
      break;
    default:
      return;
  }
  ++imuEvents;
}

// Hold i2cMutex. A reset of the sensor switches its reports off again.
bool imuEnableReports() {
  return bno.enableReport(SH2_GAME_ROTATION_VECTOR, ImuLink::REPORT_US) &&
         bno.enableReport(SH2_GYROSCOPE_CALIBRATED, ImuLink::REPORT_US) &&
         bno.enableReport(SH2_ACCELEROMETER, ImuLink::REPORT_US);
}

void addElementToArray(uint16_t*& array, size_t& currentSize, uint16_t newElement) {
    // Allocate a new array with one extra element
    uint16_t* newArray = new uint16_t[currentSize + 1];
    newArray[0] = newElement;
    memcpy(newArray + 1, array, currentSize * sizeof(uint16_t));
    // Delete the old array (free the memory)
    delete[] array;
    // Update the original pointer and size
    array = newArray;
    currentSize++;
}


// ============================================================================
// ESPNOW Callbacks: ISR-Like, Highest Priority
// ============================================================================
void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  // Validate length to prevent buffer overrun
  if (len < 1 || len > 250) return;

  // Copy message to queue for processing in espnowRxTask
  ESPNowMessage msg;
  memcpy(msg.mac, mac, 6);
  memcpy(msg.data, data, len);
  msg.len = len;
  msg.timestamp = millis();

  // Non-blocking send - drop message if queue is full
  (void)xQueueSend(rxQueue, &msg, 0);
}

void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
}


// ============================================================================
// FreeRTOS Tasks (Ranked by Priority)
// ============================================================================
// FreeRTOS Task: ESP-NOW RX Handler (Priority 3 - HIGHEST)
void espnowRxTask(void* parameter) {
  ESPNowMessage msg;

  while (true) {
    // Wait for messages from onRecv() callback (blocking)
    if (xQueueReceive(rxQueue, &msg, portMAX_DELAY) == pdTRUE) {
      uint8_t msgType = msg.data[0];

      // Handle PAIRING message
      if (msgType == PAIRING && !paired) {
        // Validate PAIRING message length
        if (msg.len < sizeof(PairingMessage)) continue;

        memcpy(&pairingData, msg.data, sizeof(pairingData));
        queuePrint(MSG_DEBUG, "[PAIRING] Pairing request from: %02X:%02X:%02X:%02X:%02X:%02X\n",
                   msg.mac[0], msg.mac[1], msg.mac[2], msg.mac[3], msg.mac[4], msg.mac[5]);

        memcpy(clientMac, msg.mac, 6);
        WiFi.softAPmacAddress(pairingData.macAddr);  // Overwrite with our own MAC
        pairingData.channel = chan;
        pairingData.id = 0;  // Server is ID 0
        addPeer(clientMac);
        esp_now_send(clientMac, (uint8_t*)&pairingData, sizeof(pairingData));
        paired = true;
        lastHeartbeatReceived = millis();

        // Update robot state and event group
        robotState = STATE_PAIRED;
        xEventGroupClearBits(eventGroup, EVENT_UNPAIRED);
        xEventGroupSetBits(eventGroup, EVENT_PAIRED);

        // Save the controller MAC address to EEPROM
        storage.savePeerMAC(clientMac);
        queuePrint(MSG_DEBUG, "[STORAGE] Saved controller MAC to EEPROM\n");
        queuePrint(MSG_INFO, "[PAIRING] Paired successfully\n");
      }
      // Handle HEARTBEAT message
      else if (msgType == HEARTBEAT && paired) {
        // Validate HEARTBEAT message length
        if (msg.len < sizeof(HeartbeatMessage)) continue;

        lastHeartbeatReceived = millis();
        queuePrint(MSG_DEBUG, "[HEARTBEAT] Received, echoing back\n");

        // Echo heartbeat back to controller
        esp_now_send(msg.mac, msg.data, msg.len);
        reportBootOnce();
      }
      // Handle DATA message
      else if (msgType == DATA && paired) {
        // Validate DATA message length
        if (msg.len < sizeof(CharMessage)) continue;

        lastHeartbeatReceived = millis();  // Any DATA also counts as "alive"
        reportBootOnce();
        memcpy(&theirMsg, msg.data, sizeof(theirMsg));
        uint8_t result = q8.parseData(theirMsg.data);

        // myMsg params
        myMsg.id = 0;  // Server ID

        if (result == 0) {
          // No special instruction
          continue;
        } else {
          // Controller requests battery level or data
          switch (result) {
            case 1: {
              // Send battery level
              queuePrint(MSG_DEBUG, "[DATA] Send battery level\n");
              xSemaphoreTake(i2cMutex, portMAX_DELAY);
              myMsg.data[0] = (uint16_t)FuelGauge.percent();
              xSemaphoreGive(i2cMutex);
              esp_now_send(clientMac, (uint8_t*)&myMsg, sizeof(myMsg));
              break;
            }

            case 2: {
              // Sync read position data
              uint16_t* posArray = q8.syncRead();
              if (rData != nullptr) {
                // If rData is not nullptr, resize posArray to append new data
                uint16_t* newData = new uint16_t[masterSize + smallerSize];
                if (newData == nullptr) {
                  queuePrint(MSG_DEBUG, "[ERROR] Memory allocation failed, dropping data\n");
                  delete[] posArray;
                  break;
                }
                memcpy(newData, rData, masterSize * sizeof(uint16_t));
                for (size_t j = 0; j < smallerSize; ++j) {
                  newData[masterSize + j] = posArray[j];
                }
                delete[] rData;
                rData = newData;
                masterSize += smallerSize;
              } else {
                // If rData is nullptr, initialize it for the first time
                rData = new uint16_t[smallerSize];
                if (rData == nullptr) {
                  queuePrint(MSG_DEBUG, "[ERROR] Memory allocation failed\n");
                  delete[] posArray;
                  break;
                }
                for (size_t j = 0; j < smallerSize; ++j) {
                  rData[j] = posArray[j];
                }
                masterSize = smallerSize;
              }
              delete[] posArray;
              break;
            }

            case 6: {
              // Telemetry: read-only snapshot of all nine servos
              prober.telemetry(myMsg.data);
              esp_now_send(clientMac, (uint8_t*)&myMsg, sizeof(myMsg));
              break;
            }

            case 7:
            case 11: {
              // Leg or head probe: runs in probeTask so heartbeats keep flowing
              ProbeRequest request;
              memcpy(request.excursion, q8.probeExcursion(), sizeof(request.excursion));
              request.pwm = q8.probePwm();
              request.head = result == 11;
              bool queued = false;
              if (!prober.busy) {
                // Lock before queueing, so no packet can reach the bus first.
                prober.busy = true;
                q8.lockMotion(true);
                queued = xQueueSend(probeQueue, &request, 0) == pdTRUE;
                if (!queued) { prober.busy = false; q8.lockMotion(false); }
              }
              if (!queued) {
                memset(myMsg.data, 0, sizeof(myMsg.data));
                myMsg.data[0] = LegProbe::TAG_PROBE;
                myMsg.data[1] = LegProbe::REFUSED_BUSY;
                esp_now_send(clientMac, (uint8_t*)&myMsg, sizeof(myMsg));
              }
              break;
            }

            case 8: {
              prober.requestAbort();
              queuePrint(MSG_INFO, "[PROBE] Abort requested\n");
              break;
            }

            case 9: {
              prober.applyCap(q8.capPwm(), myMsg.data);
              esp_now_send(clientMac, (uint8_t*)&myMsg, sizeof(myMsg));
              break;
            }

            case 12: {
              // Leg servos' P gain. Reply: tag, gain now held, bit mask of servos that confirmed it.
              uint16_t confirmed = q8.applyGain(q8.gainRequest());
              memset(myMsg.data, 0, sizeof(myMsg.data));
              myMsg.data[0] = LegProbe::TAG_GAIN;
              myMsg.data[1] = q8.pGain();
              myMsg.data[2] = confirmed;
              esp_now_send(clientMac, (uint8_t*)&myMsg, sizeof(myMsg));
              break;
            }

            case 10: {
              // Head yaw; sent often while a key is held, so no reply.
              prober.moveHead(q8.headDeg(), q8.headMs());
              break;
            }

            case 13: {
              // IMU stream: imuTask sends TAG_IMU replies at this rate until
              // the lease runs out, so a host that goes away stops it.
              uint16_t hz = q8.imuHz();
              imuStreamHz = hz > ImuLink::MAX_STREAM_HZ ? ImuLink::MAX_STREAM_HZ : hz;
              imuStreamUntil = millis() + ImuLink::LEASE_MS;
              break;
            }

            case 3: {
              // Send all recorded data in chunks
              if (rData != nullptr) {
                queuePrint(MSG_DEBUG, "[DATA] Sending %d recorded data points\n", masterSize);

                size_t totalSize = masterSize;  // total data in rData
                size_t chunkSize = 100;         // Chunk size for each ESPNow send
                size_t offset = 0;              // To track the position in rData

                // Loop to send the data in chunks
                while (offset < totalSize) {
                  // If rData is less than chunk size then use its size instead.
                  size_t currentChunkSize = (totalSize - offset < chunkSize) ? (totalSize - offset) : chunkSize;
                  memcpy(myMsg.data, &rData[offset], currentChunkSize * sizeof(uint16_t));
                  // If the chunk is smaller than 100, fill the remaining spaces with zeros
                  if (currentChunkSize < chunkSize) {
                    memset(&myMsg.data[currentChunkSize], 0, (chunkSize - currentChunkSize));
                  }
                  // Send the chunk via ESP-NOW
                  esp_now_send(clientMac, (uint8_t*)&myMsg, sizeof(myMsg));
                  // Update offset and Reset myData
                  offset += currentChunkSize;
                  memset(myMsg.data, 0, sizeof(myMsg.data));
                }
                delete[] rData;
                rData = nullptr;
                masterSize = 0;
              }
              break;
            }
          }
        }
      }
    }
  }
}

// FreeRTOS Task: Leg Probe (Priority 2). Blocking sweeps run here, not in the
// ESP-NOW task, so heartbeats and abort requests are still received.
void probeTask(void* parameter) {
  ProbeRequest request;
  DataMessage reply;
  while (true) {
    if (xQueueReceive(probeQueue, &request, portMAX_DELAY) == pdTRUE) {
      reply.id = 0;
      uint16_t status = request.head
          ? prober.runHead(request.excursion[0], request.pwm, reply.data)
          : prober.run(request.excursion, request.pwm, reply.data);
      prober.busy = false;
      q8.lockMotion(false);
      esp_now_send(clientMac, (uint8_t*)&reply, sizeof(reply));
      queuePrint(MSG_INFO, "[PROBE] Finished with status %u\n", status);
    }
  }
}

// FreeRTOS Task: IMU (Priority 2). J9 has no interrupt line, so the BNO085 is
// polled. Its samples go to the controller while a stream is asked for, and
// to USB as text while the read-out is on ('i').
void imuTask(void* parameter) {
  const uint32_t POLL_MS = 5;
  const uint32_t SEARCH_MS = 5000;
  const uint32_t PRINT_MS = 200;
  DataMessage reply;               // its own buffer: espnowRxTask fills myMsg
  reply.id = 0;
  bool found = false, reported = false, silent = false;
  uint16_t sequence = 0;
  uint32_t lastSearch = 0, lastEvent = 0, lastSent = 0, lastPrint = 0;
  bool firstSearch = true;

  while (true) {
    uint32_t now = millis();
    if (!found && (firstSearch || now - lastSearch >= SEARCH_MS)) {
      lastSearch = now;
      // Probe first: begin_I2C prints to Serial when nothing answers.
      xSemaphoreTake(i2cMutex, portMAX_DELAY);
      Wire.beginTransmission(ImuLink::ADDRESS);
      bool answers = Wire.endTransmission() == 0;
      if (answers && bno.begin_I2C(ImuLink::ADDRESS, &Wire)) {
        // Before any report: enabling them already services the sensor.
        sh2_setSensorCallback(onImuEvent, NULL);
        found = imuEnableReports();
      }
      xSemaphoreGive(i2cMutex);
      if (found) {
        queuePrint(MSG_INFO, "[IMU] BNO085 found at 0x%02X\n", ImuLink::ADDRESS);
        lastEvent = millis();
      } else if (answers && !reported) {
        queuePrint(MSG_INFO, "[IMU] BNO085 at 0x%02X did not start; power-cycle if this repeats\n",
                   ImuLink::ADDRESS);
        reported = true;
      } else if (firstSearch) {
        queuePrint(MSG_INFO, "[IMU] No BNO085 at 0x%02X on J9; looking every 5 s\n", ImuLink::ADDRESS);
      }
      firstSearch = false;
    } else if (found) {
      xSemaphoreTake(i2cMutex, portMAX_DELAY);
      // A pass reads one packet; read on while they keep bringing reports.
      for (int i = 0; i < 4; ++i) {
        uint32_t before = imuEvents;
        sh2_service();
        if (imuEvents == before) break;
        lastEvent = millis();
      }
      if (bno.wasReset()) {
        imuEnableReports();
      } else if (millis() - lastEvent > ImuLink::SILENT_MS) {
        if (!silent) queuePrint(MSG_INFO, "[IMU] No reports for 1 s; asking again\n");
        silent = true;
        imuEnableReports();
        lastEvent = millis();
      } else {
        silent = false;
      }
      xSemaphoreGive(i2cMutex);
    }

    now = millis();
    uint16_t flags = 0;
    if (found) flags |= ImuLink::FOUND;
    if (found && now - imuSample.quatMs < ImuLink::STALE_MS) flags |= ImuLink::FRESH;

    uint16_t hz = imuStreamHz;
    if (hz > 0 && paired && static_cast<int32_t>(imuStreamUntil - now) > 0 && now - lastSent >= 1000 / hz) {
      lastSent = now;
      ImuLink::encode(imuSample, flags, sequence++, now, reply.data);
      esp_now_send(clientMac, (uint8_t*)&reply, sizeof(reply));
    }

    if (imuPrint && now - lastPrint >= PRINT_MS) {
      lastPrint = now;
      if (flags & ImuLink::FRESH) {
        float rpy[3];
        ImuLink::rollPitchYaw(imuSample.quat, rpy);
        const float* a = imuSample.accel;
        queuePrint(MSG_INFO, "[IMU] roll %6.1f  pitch %6.1f  yaw %6.1f deg  |a| %5.2f m/s2  accuracy %u\n",
                   rpy[0], rpy[1], rpy[2], sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]),
                   imuSample.accuracy);
      } else {
        queuePrint(MSG_INFO, found ? "[IMU] no recent reports\n" : "[IMU] no sensor\n");
      }
    }

    vTaskDelay(pdMS_TO_TICKS(POLL_MS));
  }
}

// FreeRTOS Task: Heartbeat Monitor (Priority 2)
void heartbeatMonitorTask(void* parameter) {
  TickType_t lastWake = xTaskGetTickCount();

  while (true) {
    // Only monitor heartbeat when paired
    if (paired) {
      unsigned long now = millis();

      // Avoid underflow: only check timeout if now >= lastHeartbeatReceived
      if (now >= lastHeartbeatReceived) {
        unsigned long timeSinceLastMsg = now - lastHeartbeatReceived;

        // Check for timeout (only in auto-pairing mode)
#ifndef PERMANENT_PAIRING_MODE
        if (timeSinceLastMsg > HEARTBEAT_TIMEOUT_ROBOT) {
          queuePrint(MSG_DEBUG, "[HEARTBEAT] Timeout detected (%lums since last message)\n", timeSinceLastMsg);
          // A running probe owns the bus; it releases torque itself on abort.
          if (prober.busy) prober.requestAbort();
          else q8.toggleTorque(0);   // Disable torque hardware
          q8.resetTorqueState();     // Sync internal flag to match disabled state
          unpair();
        }
#endif
      }
    }

    // Check every 1 second
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000));
  }
}

// FreeRTOS Task: Robot State Manager (Priority 1)
void robotStateTask(void* parameter) {
  TickType_t lastStateChange = xTaskGetTickCount();
  unsigned long lastActivity = 0;
  bool firstRun = true;  // Check saved MAC on first iteration

  // Give other tasks time to start (especially serialOutputTask)
  vTaskDelay(pdMS_TO_TICKS(100));

  while (true) {
    // On first run, check for saved MAC address
    if (firstRun) {
      firstRun = false;
      if (storage.loadPeerMAC(clientMac)) {
        queuePrint(MSG_DEBUG, "[PAIRING] Found saved controller MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                   clientMac[0], clientMac[1], clientMac[2], clientMac[3], clientMac[4], clientMac[5]);
        addPeer(clientMac);
        paired = true;
        robotState = STATE_PAIRED;
        lastHeartbeatReceived = millis();
        xEventGroupClearBits(eventGroup, EVENT_UNPAIRED);
        xEventGroupSetBits(eventGroup, EVENT_PAIRED);
        queuePrint(MSG_INFO, "[PAIRING] Attempting to reconnect to saved controller\n");
      } else {
        queuePrint(MSG_INFO, "[PAIRING] No saved MAC found - waiting for pairing request\n");
      }
    }

    unsigned long now = millis();
    RobotState currentState = robotState;

    switch (currentState) {
      case STATE_UNPAIRED: {
        // Slow blink every 2 seconds
        if (now - lastActivity >= 2000) {
          lastActivity = now;
          digitalWrite(LED_PIN, HIGH);
          vTaskDelay(pdMS_TO_TICKS(200));
          digitalWrite(LED_PIN, LOW);
          queuePrint(MSG_DEBUG, "[PAIRING] Waiting for pairing...\n");
        }
        break;
      }

      case STATE_PAIRED: {
        // Double blink every 2 seconds (waiting for torque enable)
        if (now - lastActivity >= 2000) {
          lastActivity = now;
          for (int i = 0; i < 2; i++) {
            digitalWrite(LED_PIN, HIGH);
            vTaskDelay(pdMS_TO_TICKS(200));
            digitalWrite(LED_PIN, LOW);
            vTaskDelay(pdMS_TO_TICKS(300));
          }

          // Try to start robot (enable torque)
          if (q8.commStart()) {
            robotState = STATE_STARTED;
            started = true;
            xEventGroupSetBits(eventGroup, EVENT_STARTED);
            queuePrint(MSG_INFO, "[STATE] Robot started!\n");
            lastActivity = now;  // Reset for breathing pattern
          } else {
            queuePrint(MSG_DEBUG, "[STATE] Waiting for robot start...\n");
          }
        }
        break;
      }

      case STATE_STARTED: {
        // Breathing LED pattern every 10 seconds
        if (now - lastActivity >= 10000) {
          lastActivity = now;

          for (int brightness = 0; brightness <= 255; brightness += 2) {
            analogWrite(LED_PIN, brightness);
            vTaskDelay(pdMS_TO_TICKS(2));
          }
          for (int brightness = 255; brightness >= 0; brightness -= 2) {
            analogWrite(LED_PIN, brightness);
            vTaskDelay(pdMS_TO_TICKS(2));
          }
        }
        break;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(100));  // Check state every 100ms
  }
}

// FreeRTOS Task: Serial Output Handler (Priority 1)
void serialOutputTask(void* parameter) {
  SerialMessage msg;

  while (true) {
    // Check for serial output messages (blocking with timeout)
    if (xQueueReceive(debugQueue, &msg, pdMS_TO_TICKS(10)) == pdTRUE) {
      // Print based on message type
      if (msg.type == MSG_INFO) {
        // INFO messages always printed
        Serial.print(msg.text);
      } else if (msg.type == MSG_DEBUG && debugMode) {
        // DEBUG messages only when debugMode is ON
        Serial.print(msg.text);
      }
    }

    // Check for incoming serial commands
#ifdef PERMANENT_PAIRING_MODE
    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'p') {
        queuePrint(MSG_INFO, "[PAIRING] Force pairing mode requested\n");
        q8.toggleTorque(0);        // Disable torque hardware
        q8.resetTorqueState();     // Sync internal flag to match disabled state
        unpair();
      } else if (c == 'd') {
        debugMode = !debugMode;
        queuePrint(MSG_INFO, "Debug mode: %s\n", debugMode ? "ON" : "OFF");
      } else if (c == 'i') {
        imuPrint = !imuPrint;
        queuePrint(MSG_INFO, "IMU read-out: %s\n", imuPrint ? "ON" : "OFF");
      }
    }
#endif

    // Low priority - yield to other tasks
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}


// ============================================================================
// Arduino Setup. Configures FreeRTOS tasks, ESP-NOW, and other hardware.
// ============================================================================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  // delay(2000);  // Useful for debugging

  bool initSuccess = true;

  // FreeRTOS Initialization
  // Create queues
  rxQueue = xQueueCreate(10, sizeof(ESPNowMessage));
  if (rxQueue == NULL) {
    Serial.println("[RTOS] Failed to create RX queue");
    initSuccess = false;
  }

  debugQueue = xQueueCreate(20, sizeof(SerialMessage));
  if (debugQueue == NULL) {
    Serial.println("[RTOS] Failed to create debug queue");
    initSuccess = false;
  }

  // Create event group for task synchronization
  eventGroup = xEventGroupCreate();
  if (eventGroup == NULL) {
    Serial.println("[RTOS] Failed to create event group");
    initSuccess = false;
  }

  i2cMutex = xSemaphoreCreateMutex();
  if (i2cMutex == NULL) {
    Serial.println("[RTOS] Failed to create I2C mutex");
    initSuccess = false;
  }

  // Create FreeRTOS tasks
  // Create serial output task (Priority 1)
  BaseType_t taskCreated = xTaskCreate(
    serialOutputTask,   // Task function
    "SerialOutput",     // Task name
    2048,               // Stack size (bytes)
    NULL,               // Parameters
    1,                  // Priority (low)
    NULL                // Task handle
  );
  if (taskCreated != pdPASS) {
    Serial.println("[RTOS] Failed to create serial output task");
    initSuccess = false;
  }

  // Create ESP-NOW RX handler task (Priority 3)
  taskCreated = xTaskCreate(
    espnowRxTask,       // Task function
    "ESPNowRX",         // Task name
    4096,               // Stack size (bytes) - larger for message processing
    NULL,               // Parameters
    3,                  // Priority (high - processes incoming messages)
    NULL                // Task handle
  );
  if (taskCreated != pdPASS) {
    Serial.println("[RTOS] Failed to create ESP-NOW RX task");
    initSuccess = false;
  }

  // Create heartbeat monitor task (Priority 2)
  taskCreated = xTaskCreate(
    heartbeatMonitorTask, // Task function
    "HeartbeatMonitor",   // Task name
    2048,                 // Stack size (bytes)
    NULL,                 // Parameters
    2,                    // Priority (medium - monitors connection)
    NULL                  // Task handle
  );
  if (taskCreated != pdPASS) {
    Serial.println("[RTOS] Failed to create heartbeat monitor task");
    initSuccess = false;
  }

  probeQueue = xQueueCreate(1, sizeof(ProbeRequest));
  if (probeQueue == NULL) {
    Serial.println("[RTOS] Failed to create probe queue");
    initSuccess = false;
  }

  // Create leg probe task (Priority 2)
  taskCreated = xTaskCreate(
    probeTask,          // Task function
    "LegProbe",         // Task name
    4096,               // Stack size (bytes)
    NULL,               // Parameters
    2,                  // Priority (below ESP-NOW RX, so aborts get through)
    NULL                // Task handle
  );
  if (taskCreated != pdPASS) {
    Serial.println("[RTOS] Failed to create leg probe task");
    initSuccess = false;
  }

  // Create robot state manager task (Priority 1)
  taskCreated = xTaskCreate(
    robotStateTask,     // Task function
    "RobotState",       // Task name
    4096,               // Stack size (bytes) - larger for LED patterns and state logic
    NULL,               // Parameters
    1,                  // Priority (low - manages LED patterns)
    NULL                // Task handle
  );
  if (taskCreated != pdPASS) {
    Serial.println("[RTOS] Failed to create robot state task");
    initSuccess = false;
  }

  // Check if all FreeRTOS initialization succeeded
  if (!initSuccess) {
    Serial.println("[RTOS] Initialization failed - halting system");
    while(1) { delay(1000); }  // Halt system indefinitely
  }

  // Init Wi-Fi
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("esp-server", nullptr, chan); // Optional, just to enable softAP mode
  chan = WiFi.channel();
  WiFi.softAPmacAddress(serverMac);

  // Init ESP-NOW (after FreeRTOS primitives are ready)
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onRecv);  // Set up callback when data is received.

  // I2C: the fuel gauge, and the BNO085 on J9 (SDA D4, SCL D5).
  Wire.begin();
  Wire.setClock(ImuLink::I2C_HZ);

  // MAX17043 Init
  if (FuelGauge.begin()){
    FuelGauge.reset(); // Reset the device.
    delay(250);
    FuelGauge.quickstart();
    delay(125);
    displayReading(); // Display an initial reading.
  } else{
    Serial.println("[ROBOT] MAX17043 NOT found. Continuing\n");
  }

  // Initialize Dynamixel object
  q8.begin();

  // IMU task last: it needs Wire, and starting the sensor takes a moment
  // that should not hold up the servo setup.
  if (xTaskCreate(imuTask, "IMU", 4096, NULL, 2, NULL) != pdPASS) {
    Serial.println("[RTOS] Failed to create IMU task");
  }
}

// Loop does nothing - all work done in FreeRTOS tasks
void loop() {
  delay(1);
}