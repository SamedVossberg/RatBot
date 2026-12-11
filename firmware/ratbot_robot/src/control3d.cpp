// 3D control on the robot: the BNO085 and the IMU walking policy. See control3d.h.
#include "control3d.h"

#include <Adafruit_BNO08x.h>
#include <Wire.h>

#include "joystickControl.h"
#include "q8Dynamixel.h"

namespace control3d {
namespace {

const uint32_t IMU_PERIOD_US = 5000;   // both reports at 200 Hz, as trained
const uint32_t IMU_STALE_MS = 50;      // a report older than this stops the walk
const uint32_t LINK_EXPIRY_MS = 150;   // a stick older than this counts as centred, and must be centred again
const uint32_t LINK_STOP_MS = 1000;    // no stick for this long: slow to a stop and hand back
const uint32_t STATUS_MS = 200;
const int EASE_FRAMES = 100;           // 0.5 s from the standing pose into the gait
const float UPRIGHT_Z = -0.85f;        // gravity's body z to start: tilted less than 32 deg
const float FALL_Z = -0.5f;            // past 60 deg: stop at once

// BNO085 chip axes -> body axes (x forward, y left, z up): body = (-chip_y, chip_x, chip_z), the way the CAD mounts
// it (the MuJoCo model's imu site, turned +90 deg about z). Check it on the robot before the first floor trial
// (python-tools README, 3D control): the GUI's IMU check prints both vectors.
void toBody(const float c[3], float b[3]) {
  b[0] = -c[1];
  b[1] = c[0];
  b[2] = c[2];
}

struct Imu {
  float gyro[3] = {0, 0, 0};   // rad/s, body axes
  float grav[3] = {0, 0, -1};  // unit, body axes
  uint32_t gyroMs = 0, gravMs = 0;
};

struct Stick {
  float x = 0, y = 0;
  uint16_t seq = 0;
  uint8_t mode = 0;
  uint32_t ms = 0;
};

q8Dynamixel* q8 = nullptr;
SemaphoreHandle_t bus = nullptr;
Sender send = nullptr;
Adafruit_BNO08x bno(-1);
uint8_t imuAddr = 0;

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;   // imu, stick and the requests below
Imu imu;
Stick stick;
bool startReq = false, stopReq = false, reportReq = false;
volatile bool torqueReq = false;

// Owned by the control task.
State state = OFF;
Reason reason = NONE;
bool armed = true;          // a start needs a stop packet (mode 0) since the last walk ended
bool needNeutral = true;
uint16_t inferUs = 0, worstUs = 0, late = 0;
JoystickControl ctl;

void enableReports() {
  bool ok = bno.enableReport(SH2_GAME_ROTATION_VECTOR, IMU_PERIOD_US);
  ok &= bno.enableReport(SH2_GYROSCOPE_CALIBRATED, IMU_PERIOD_US);
  if (!ok) Serial.println("[IMU] Could not enable the BNO085 reports");
}

void imuTask(void*) {
  sh2_SensorValue_t ev;
  for (;;) {
    if (bno.wasReset()) enableReports();
    for (int n = 0; n < 8 && bno.getSensorEvent(&ev); ++n) {
      float c[3], b[3];
      if (ev.sensorId == SH2_GAME_ROTATION_VECTOR) {
        // Gravity (world -z) in chip axes: the quaternion turns chip axes into the world's (z up).
        const auto& q = ev.un.gameRotationVector;
        c[0] = -2.0f * (q.i * q.k - q.real * q.j);
        c[1] = -2.0f * (q.j * q.k + q.real * q.i);
        c[2] = -(1.0f - 2.0f * (q.i * q.i + q.j * q.j));
        toBody(c, b);
        portENTER_CRITICAL(&lock);
        memcpy(imu.grav, b, sizeof(b));
        imu.gravMs = millis();
        portEXIT_CRITICAL(&lock);
      } else if (ev.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        c[0] = ev.un.gyroscope.x;
        c[1] = ev.un.gyroscope.y;
        c[2] = ev.un.gyroscope.z;
        toBody(c, b);
        portENTER_CRITICAL(&lock);
        memcpy(imu.gyro, b, sizeof(b));
        imu.gyroMs = millis();
        portEXIT_CRITICAL(&lock);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

uint16_t enc(float v, float scale) {
  const long n = lroundf(v * scale) + 32768;
  return static_cast<uint16_t>(n < 0 ? 0 : (n > 65535 ? 65535 : n));
}

void sendStatus(const Imu& m, bool fresh, uint32_t now, uint16_t seq) {
  uint16_t d[100] = {0};
  d[0] = TAG_JOY;
  d[1] = state;
  d[2] = reason;
  d[3] = (imuAddr ? 1 : 0) | (fresh ? 2 : 0);
  for (int i = 0; i < 3; ++i) {
    d[4 + i] = enc(m.gyro[i], 1000.0f);    // mrad/s
    d[7 + i] = enc(m.grav[i], 10000.0f);
  }
  d[10] = enc(ctl.cmd[0], 1000.0f);        // mm/s
  d[11] = enc(ctl.cmd[1], 1000.0f);        // mrad/s
  d[12] = inferUs;
  d[13] = worstUs;
  d[14] = late;
  d[15] = seq;
  const uint32_t age = now - min(m.gyroMs, m.gravMs);
  d[16] = static_cast<uint16_t>(age > 65535 ? 65535 : age);
  d[17] = needNeutral;
  d[18] = imuAddr;
  d[19] = static_cast<uint16_t>(ctl.level);   // stand mode: 0 parked, jp::GATE_FADE walking
  send(d);
  worstUs = 0;
}

void write(const float deg[8]) {
  xSemaphoreTake(bus, portMAX_DELAY);
  if (!torqueReq) q8->writeDegrees(deg);   // torque may have gone off while this waited for the bus
  xSemaphoreGive(bus);
}

void finish(Reason why) {
  state = OFF;
  reason = why;
  armed = false;
  q8->setJoystick(false);
  Serial.printf("[3D] Stopped (reason %u)\n", why);
}

void controlTask(void*) {
  static float frames[4][jp::JOINTS], from[jp::JOINTS], to[jp::JOINTS], turns[jp::JOINTS];
  int k = 0, ease = 0;
  uint32_t lastStatus = 0;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    if (xTaskDelayUntil(&wake, pdMS_TO_TICKS(5)) == pdFALSE && state != OFF) {
      ++late;
      if (xTaskGetTickCount() - wake > pdMS_TO_TICKS(20)) wake = xTaskGetTickCount();   // no burst of frames
    }
    const uint32_t t0 = micros(), now = millis();
    Imu m;
    Stick s;
    portENTER_CRITICAL(&lock);
    m = imu;
    s = stick;
    const bool start = startReq, stopSeen = stopReq;
    bool tell = reportReq;              // a status reply this tick
    startReq = stopReq = reportReq = false;
    portEXIT_CRITICAL(&lock);
    const bool fresh = imuAddr && now - m.gyroMs < IMU_STALE_MS && now - m.gravMs < IMU_STALE_MS;
    const State before = state;

    if (torqueReq) {
      if (state != OFF) finish(TORQUE);
      torqueReq = false;
    }
    if (state == OFF) {
      if (stopSeen) armed = true;
      if (start && armed) {
        armed = false;
        tell = true;                    // started, or why not
        Reason why = !q8->commStart() ? NO_TORQUE : q8->motionLocked() ? BUSY : !imuAddr ? NO_IMU
                   : !fresh ? IMU_STALE : m.grav[2] > UPRIGHT_Z ? NOT_UPRIGHT : NONE;
        if (why == NONE) {
          xSemaphoreTake(bus, portMAX_DELAY);
          if (!q8->lastGoalDeg(from)) {
            why = NO_POSE;
          } else {
            // Trained at P gain 400 with the servos' profile off: frames go out as they are.
            if (q8->pGain() != jp::P_GAIN) q8->applyGain(jp::P_GAIN);
            q8->setProfile(0);
            q8->setJoystick(true);
          }
          xSemaphoreGive(bus);
        }
        reason = why;
        if (why == NONE) {
          // Ease from the pose the GUI left the legs in to the gait's first pose. The GUI adds whole turns to joints
          // whose servo reading sits a turn away from the model (espnow.set_turn_offsets); keep them.
          ctl.reset();
          ctl.reference(0.0f, to);
          JoystickControl::clamp(to);
          for (int i = 0; i < jp::JOINTS; ++i) {
            to[i] = JoystickControl::wireDeg(i, to[i]);
            turns[i] = 360.0f * roundf((from[i] - to[i]) / 360.0f);
            to[i] += turns[i];
          }
          ease = 0;
          late = 0;
          needNeutral = true;
          state = EASING;
          Serial.println("[3D] Easing into the gait");
        }
        wake = xTaskGetTickCount();
      }
    } else if (state == EASING) {
      float deg[jp::JOINTS];
      const float a = static_cast<float>(++ease) / EASE_FRAMES, w = a * a * (3.0f - 2.0f * a);
      for (int i = 0; i < jp::JOINTS; ++i) deg[i] = from[i] + (to[i] - from[i]) * w;
      write(deg);
      if (ease == EASE_FRAMES) {
        state = WALKING;
        k = 0;
      }
    } else {
      bool wrote = false;
      if (k == 0) {
        const uint32_t age = now - s.ms;
        if (state == WALKING && s.mode == 0) state = STOPPING, reason = OPERATOR;
        if (state == WALKING && !fresh) state = STOPPING, reason = IMU_STALE;
        if (state == WALKING && age > LINK_STOP_MS) state = STOPPING, reason = LINK;
        float target[2] = {0.0f, 0.0f};
        if (state == WALKING && age <= LINK_EXPIRY_MS) {
          if (JoystickControl::neutral(s.x, s.y)) needNeutral = false;
          if (!needNeutral) JoystickControl::stickTarget(s.x, s.y, target);
        } else {
          needNeutral = true;
        }
        if (fresh && m.grav[2] > FALL_Z) {
          finish(FELL);                    // the legs keep the last goal
          wrote = true;
        } else if (state == STOPPING && fabsf(ctl.cmd[0]) < 1e-3f && fabsf(ctl.cmd[1]) < 1e-3f) {
          finish(reason);                  // treading in place: a few degrees around a standing pose
          wrote = true;
        } else {
          const float sensed[6] = {m.gyro[0], m.gyro[1], m.gyro[2], m.grav[0], m.grav[1], m.grav[2]};
          const uint32_t ti = micros();
          ctl.tick(target, sensed, frames);
          inferUs = static_cast<uint16_t>(min<uint32_t>(micros() - ti, 65535));
        }
      }
      if (!wrote) {
        float deg[jp::JOINTS];
        for (int i = 0; i < jp::JOINTS; ++i) deg[i] = JoystickControl::wireDeg(i, frames[k][i]) + turns[i];
        write(deg);
        k = (k + 1) & 3;
      }
    }

    worstUs = static_cast<uint16_t>(max<uint32_t>(worstUs, min<uint32_t>(micros() - t0, 65535)));
    if (tell || state != before || (state != OFF && now - lastStatus >= STATUS_MS)) {
      sendStatus(m, fresh, now, s.seq);
      lastStatus = now;
    }
  }
}

}  // namespace

void begin(q8Dynamixel& robot, SemaphoreHandle_t busMutex, Sender sender) {
  q8 = &robot;
  bus = busMutex;
  send = sender;
  Wire.begin();            // a no-op if the fuel gauge started the bus; setClock needs it started
  Wire.setClock(400000);   // both 200 Hz reports; the fuel gauge shares the bus
  for (uint8_t addr : {0x4A, 0x4B}) {
    if (bno.begin_I2C(addr, &Wire)) {
      imuAddr = addr;
      break;
    }
  }
  if (imuAddr) {
    enableReports();
    Serial.printf("[IMU] BNO085 at 0x%02X\n", imuAddr);
    xTaskCreate(imuTask, "IMU", 4096, nullptr, 2, nullptr);
  } else {
    Serial.println("[IMU] BNO085 not found: 3D control stays off");
  }
  // Above the ESP-NOW task (3): the 5 ms goal writes keep their time while packets are handled.
  xTaskCreate(controlTask, "Control3D", 6144, nullptr, 4, nullptr);
}

void packet(const float fields[4]) {
  const float x = isfinite(fields[0]) ? fields[0] : 0.0f, y = isfinite(fields[1]) ? fields[1] : 0.0f;
  const uint16_t seq = static_cast<uint16_t>(fields[2]);
  const uint8_t mode = static_cast<uint8_t>(fields[3]);
  const uint32_t now = millis();
  portENTER_CRITICAL(&lock);
  // Discard a packet older than the last one (ESP-NOW does not reorder, but the laptop may restart its count).
  const bool newer = stick.ms == 0 || static_cast<int16_t>(seq - stick.seq) > 0 || now - stick.ms > 500;
  if (newer && mode == 2) {
    reportReq = true;
  } else if (newer) {
    stick.x = constrain(x, -1.0f, 1.0f);
    stick.y = constrain(y, -1.0f, 1.0f);
    stick.seq = seq;
    stick.mode = mode;
    stick.ms = now;
    if (mode == 1) startReq = true;
    if (mode == 0) stopReq = true;
  }
  portEXIT_CRITICAL(&lock);
}

void torqueOff() { torqueReq = true; }

}  // namespace control3d
