// 3D control on the robot: the BNO085 and the IMU walking policy. See control3d.h.
#include "control3d.h"

#include <Adafruit_BNO08x.h>
#include <Wire.h>
#include <esp_system.h>

#include "bodyTilt.h"
#include "headingHold.h"
#include "joystickControl.h"
#include "q8Dynamixel.h"

namespace control3d {
namespace {

const uint32_t IMU_PERIOD_US = 5000;   // both reports at 200 Hz, as trained
const uint32_t IMU_STALE_MS = 50;      // a report older than this stops the walk
const uint32_t IMU_REENABLE_MS = 200;  // no report this long: enable the reports again
const uint32_t IMU_RESET_MS = 500;     // still none: reset the BNO085, and again every IMU_RESET_EVERY_MS
const uint32_t IMU_RESET_EVERY_MS = 1000;
const uint32_t IMU_REOPEN_MS = 4000;   // none even so: close the driver and look for the BNO085 from scratch
const uint32_t IMU_SEARCH_MS = 1000;   // not found: look again this often
const uint32_t LINK_EXPIRY_MS = 150;   // a stick older than this counts as centred, and must be centred again
const uint32_t LINK_STOP_MS = 1000;    // no stick for this long: slow to a stop and hand back
const uint32_t STATUS_MS = 20;         // each policy step: the GUI's 3D view follows the legs and the body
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
  float heading = 0;           // rad about the vertical, left positive, from where the BNO085 started
  uint32_t gyroMs = 0, gravMs = 0;
};

struct Stick {
  float x = 0, y = 0;     // left stick: walk and steer
  float rx = 0, ry = 0;   // right stick: tilt the body
  uint16_t seq = 0;
  uint8_t mode = 0;
  uint32_t ms = 0;
};

q8Dynamixel* q8 = nullptr;
SemaphoreHandle_t bus = nullptr;
Sender send = nullptr;
Adafruit_BNO08x bno(-1);
volatile uint8_t imuAddr = 0;   // the BNO085's, once the IMU task has found and opened it; 0 while it looks
// Written by the IMU task, sent in the status replies: report gaps past IMU_STALE_MS and the longest gap (ms), the
// watchdog's kicks, the resets the BNO085 reported (the watchdog's included), the searches that found no BNO085 and
// the times it was closed and looked for again.
volatile uint16_t imuDropouts = 0, imuLongestGap = 0, imuReenables = 0, imuResetsAsked = 0, imuResets = 0;
volatile uint16_t imuSearches = 0, imuReopens = 0;

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;   // imu, stick and the requests below
Imu imu;
Stick stick;
bool startReq = false, stopReq = false, reportReq = false;
uint8_t startMode = 0;      // the mode that asked to start: 1 walk, 3 tilt
volatile bool torqueReq = false;

// Owned by the control task.
State state = OFF;
Reason reason = NONE;
bool armed = true;          // a start needs a stop packet (mode 0) since the last walk ended
bool needNeutral = true;
uint16_t inferUs = 0, worstUs = 0, late = 0;
// When the last start's servo setup ended. That setup (the P gain and profiles written and read back on all eight
// servos) holds the CPU about 60 ms, above the IMU task, which reports nothing meanwhile: on the robot every start
// then saw a 59-64 ms gap and stopped at once on IMU_STALE (2026-12-18). The IMU's age counts from here at the most.
uint32_t setupMs = 0;
float sentDeg[jp::JOINTS] = {0};   // the leg goals last written (wire degrees), for the GUI's 3D view
JoystickControl ctl;
BodyTilt tilt;
heading::Hold hold;

void enableReports() {
  bool ok = bno.enableReport(SH2_GAME_ROTATION_VECTOR, IMU_PERIOD_US);
  ok &= bno.enableReport(SH2_GYROSCOPE_CALIBRATED, IMU_PERIOD_US);
  if (!ok) Serial.println("[IMU] Could not enable the BNO085 reports");
}

uint16_t sat(uint32_t v) { return static_cast<uint16_t>(v > 65535 ? 65535 : v); }

// SDA held low for a millisecond: a device stopped mid-transfer, as the BNO085 can when the robot browns out and
// restarts while it keeps running (no reset line reaches it).
bool busStuck() {
  for (int i = 0; i < 3; ++i) {
    if (digitalRead(SDA) == HIGH) return false;
    delayMicroseconds(500);
  }
  return true;
}

// Clock SCL until the device lets SDA go, then send a stop, the usual I2C bus recovery.
void freeBus() {
  Wire.end();
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9 && digitalRead(SDA) == LOW; ++i) {
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(5);
  }
  pinMode(SDA, OUTPUT_OPEN_DRAIN);   // a stop: SDA rises while SCL is high
  digitalWrite(SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(SDA, HIGH);
  delayMicroseconds(5);
  Wire.begin();
  Wire.setClock(400000);             // both 200 Hz reports; the fuel gauge shares the bus
  Serial.println("[IMU] SDA was held low: freed the I2C bus");
}

bool answers(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Find the BNO085 and open it: true with imuAddr set. begin_I2C opens the driver's only session as soon as the address
// answers, and keeps it if it then fails, so every later begin_I2C would fail too: a failure past the address check
// closes it again. (Only an address that stops answering between this check and begin_I2C's own, microseconds later,
// would fail before the session opens, and sh2_close would then crash.)
bool search() {
  if (busStuck()) freeBus();
  for (uint8_t addr : {0x4A, 0x4B}) {
    if (!answers(addr)) continue;
    if (bno.begin_I2C(addr, &Wire)) {
      bno.wasReset();      // the reset begin_I2C asked for; later ones count in imuResets
      enableReports();
      imuAddr = addr;
      return true;
    }
    sh2_close();
  }
  return false;
}

void imuTask(void*) {
  sh2_SensorValue_t ev;
  uint32_t last = 0;                 // the last report
  uint32_t due = IMU_REENABLE_MS;    // quiet this long after it: the watchdog's next kick
  for (;;) {
    if (!imuAddr) {
      // Not found yet, or closed: look for it every second, so a BNO085 that was not ready at boot (after a brownout,
      // say) or went quiet for good comes back without a restart.
      if (search()) {
        Serial.printf("[IMU] BNO085 at 0x%02X\n", imuAddr);
        last = millis();
        due = IMU_REENABLE_MS;
      } else {
        if (imuSearches == 0) Serial.println("[IMU] BNO085 not found: looking again every second");
        imuSearches = sat(imuSearches + 1u);
        vTaskDelay(pdMS_TO_TICKS(IMU_SEARCH_MS));
      }
      continue;
    }
    if (bno.wasReset()) {
      imuResets = imuResets + 1;
      enableReports();
    }
    for (int n = 0; n < 8 && bno.getSensorEvent(&ev); ++n) {
      float c[3], b[3];
      if (ev.sensorId == SH2_GAME_ROTATION_VECTOR || ev.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        const uint32_t now = millis(), gap = now - last;
        if (gap > IMU_STALE_MS) imuDropouts = imuDropouts + 1;
        if (gap > imuLongestGap) imuLongestGap = sat(gap);
        last = now;
        due = IMU_REENABLE_MS;
      }
      if (ev.sensorId == SH2_GAME_ROTATION_VECTOR) {
        // Gravity (world -z) in chip axes: the quaternion turns chip axes into the world's (z up).
        const auto& q = ev.un.gameRotationVector;
        c[0] = -2.0f * (q.i * q.k - q.real * q.j);
        c[1] = -2.0f * (q.j * q.k + q.real * q.i);
        c[2] = -(1.0f - 2.0f * (q.i * q.i + q.j * q.j));
        toBody(c, b);
        // Heading: the body's x axis (chip -y) turned into the world, about its z axis.
        const float heading = atan2f(-(1.0f - 2.0f * (q.i * q.i + q.k * q.k)), -2.0f * (q.i * q.j - q.real * q.k));
        portENTER_CRITICAL(&lock);
        memcpy(imu.grav, b, sizeof(b));
        imu.heading = heading;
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
    // Watchdog: the BNO085 has gone quiet on the robot (2026-12-14). Enable the reports again; if that does not bring
    // them back, reset it with the packet begin_I2C sends (the reset then shows in wasReset). Still nothing: close the
    // driver and look for it from scratch, the bus freed first if it is stuck. 3D control refuses to start meanwhile.
    if (millis() - last > IMU_REOPEN_MS) {
      Serial.printf("[IMU] No report for %lu ms: closing the BNO085 and looking for it again\n", millis() - last);
      imuReopens = sat(imuReopens + 1u);
      imuAddr = 0;
      sh2_close();
      continue;
    }
    if (millis() - last > due) {
      if (due == IMU_REENABLE_MS) {
        imuReenables = imuReenables + 1;
        Serial.printf("[IMU] No report for %lu ms: enabling the reports again\n", millis() - last);
        enableReports();
        due = IMU_RESET_MS;
      } else {
        imuResetsAsked = imuResetsAsked + 1;
        Serial.printf("[IMU] No report for %lu ms: resetting the BNO085\n", millis() - last);
        sh2_devReset();
        due += IMU_RESET_EVERY_MS;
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
  d[16] = sat(age);
  d[17] = needNeutral;
  d[18] = imuAddr;
  d[19] = static_cast<uint16_t>(ctl.level);   // stand mode: 0 parked, jp::GATE_FADE walking
  for (int i = 0; i < 2; ++i) {                // body tilt, 0.01 deg: roll (right side down), pitch (nose down)
    d[20 + i] = enc(tilt.angle[i], 100.0f);    // the legs' tilt, trim included
    d[22 + i] = enc(tilt.measured[i], 100.0f); // the IMU's since before the feet moved
    d[24 + i] = enc(tilt.trim[i], 100.0f);
  }
  d[26] = esp_reset_reason();                  // why the robot last started (esp_reset_reason_t): 9 brownout
  d[27] = sat(now / 1000);                     // s since then
  d[28] = imuDropouts;
  d[29] = imuLongestGap;
  d[30] = imuReenables;
  d[31] = imuResetsAsked;
  d[32] = imuResets;
  // For the GUI's 3D view: the leg goals last written (wire degrees, 0.05 deg), the heading (0.1 mrad) and the time
  // of this reply (ms, low 16 bits). d[33] marks the fields, which firmware before them leaves at 0.
  d[33] = 1;
  for (int i = 0; i < jp::JOINTS; ++i) d[34 + i] = enc(sentDeg[i], 20.0f);
  d[42] = enc(m.heading, 10000.0f);
  d[43] = static_cast<uint16_t>(now);
  d[44] = imuSearches;                         // searches that found no BNO085
  d[45] = imuReopens;                          // times it went quiet for good and was looked for again
  d[46] = hold.engaged;                        // heading hold: holding, and its heading error (0.01 deg, + left)
  d[47] = enc(hold.error * 57.29578f, 100.0f);
  send(d);
  worstUs = 0;
}

void write(const float deg[8]) {
  xSemaphoreTake(bus, portMAX_DELAY);
  if (!torqueReq) {                         // torque may have gone off while this waited for the bus
    q8->writeDegrees(deg);
    memcpy(sentDeg, deg, sizeof(sentDeg));
  }
  xSemaphoreGive(bus);
}

void finish(Reason why) {
  state = OFF;
  reason = why;
  armed = false;
  q8->setJoystick(false);
  Serial.printf("[3D] Stopped (reason %u)\n", why);
}

// The legs stand in the GUI's standing pose: from (wire degrees, as commanded) within tilt::STANCE_TOLERANCE of it,
// give or take whole turns, which go to turns.
bool standing(const float from[jp::JOINTS], float turns[jp::JOINTS]) {
  for (int i = 0; i < jp::JOINTS; ++i) {
    turns[i] = 360.0f * roundf((from[i] - tilt::STANCE_DEG[i]) / 360.0f);
    if (fabsf(from[i] - turns[i] - tilt::STANCE_DEG[i]) > tilt::STANCE_TOLERANCE) return false;
  }
  return true;
}

void controlTask(void*) {
  static float frames[4][jp::JOINTS], from[jp::JOINTS], to[jp::JOINTS], turns[jp::JOINTS], tilted[jp::JOINTS];
  bool tiltFrames = false;   // 3D control: the parked pose goes out tilted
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
    const uint8_t asked = startMode;
    bool tell = reportReq;              // a status reply this tick
    startReq = stopReq = reportReq = false;
    portEXIT_CRITICAL(&lock);
    const bool fresh = imuAddr && now - max(m.gyroMs, setupMs) < IMU_STALE_MS &&
                       now - max(m.gravMs, setupMs) < IMU_STALE_MS;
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
        const bool tilting = asked == 3;
        Reason why = !q8->commStart() ? NO_TORQUE : q8->motionLocked() ? BUSY : !imuAddr ? NO_IMU
                   : !fresh ? IMU_STALE : m.grav[2] > UPRIGHT_Z ? NOT_UPRIGHT : NONE;
        if (why == NONE) {
          xSemaphoreTake(bus, portMAX_DELAY);
          if (!q8->lastGoalDeg(from)) {
            why = NO_POSE;
          } else if (tilting && !standing(from, turns)) {
            why = NOT_STANDING;
          } else {
            // Trained at P gain 400 with the servos' profile off: frames go out as they are. A tilt keeps the gain.
            if (!tilting && q8->pGain() != jp::P_GAIN) q8->applyGain(jp::P_GAIN);
            q8->setProfile(0);
            q8->setJoystick(true);
            setupMs = millis();
          }
          xSemaphoreGive(bus);
        }
        reason = why;
        tilt.reset();
        if (why == NONE && tilting) {
          k = 0;
          late = 0;
          state = TILTING;
          Serial.println("[3D] Tilting");
        } else if (why == NONE) {
          // Ease from the pose the GUI left the legs in to the gait's first pose. The GUI adds whole turns to joints
          // whose servo reading sits a turn away from the model (espnow.set_turn_offsets); keep them.
          ctl.reset();
          hold.reset();
          tiltFrames = false;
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
    } else if (state == TILTING) {
      // Standing in the GUI's pose: the right stick tilts the body. Level again (stick centred for a second, a stop,
      // or the stick or the IMU gone), the legs go back to the standing pose and the GUI gets them back.
      if (k == 0) {
        const uint32_t age = now - s.ms;
        const bool allowed = s.mode == 3 && age <= LINK_EXPIRY_MS && fresh;
        if (fresh && m.grav[2] > FALL_Z) {
          finish(FELL);                    // the legs keep the last goal
        } else {
          tilt.step(s.rx, s.ry, allowed, m.grav, fresh);
          float deg[jp::JOINTS];
          if (!tilt.engaged()) {
            for (int i = 0; i < jp::JOINTS; ++i) deg[i] = tilt::STANCE_DEG[i] + turns[i];
            write(deg);
            finish(s.mode != 3 ? OPERATOR : age > LINK_EXPIRY_MS ? LINK : !fresh ? IMU_STALE : NONE);
          } else if (tilt.pose(tilt::STANCE_DEG, deg)) {
            for (int i = 0; i < jp::JOINTS; ++i) deg[i] += turns[i];
            write(deg);
          }
        }
      }
      k = (k + 1) & 3;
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
        const bool linked = state == WALKING && age <= LINK_EXPIRY_MS;
        if (linked) {
          if (JoystickControl::neutral(s.x, s.y)) needNeutral = false;
          if (!needNeutral) JoystickControl::stickTarget(s.x, s.y, target);
        } else {
          needNeutral = true;
        }
        // The right stick tilts the body only while the gait is parked and the left stick centred. The left stick
        // levels it again, and walking starts once the legs are back in the parked pose.
        tilt.step(s.rx, s.ry, linked && ctl.level == 0 && target[0] == 0.0f && target[1] == 0.0f, m.grav, fresh);
        if (tilt.engaged()) target[0] = target[1] = 0.0f;
        hold.step(target, ctl.cmd, m.heading);   // walking with the turn axis centred: keep the heading
        if (fresh && m.grav[2] > FALL_Z) {
          finish(FELL);                    // the legs keep the last goal
          wrote = true;
        } else if (state == STOPPING && fabsf(ctl.cmd[0]) < 1e-3f && fabsf(ctl.cmd[1]) < 1e-3f && !tilt.engaged()) {
          finish(reason);                  // treading in place: a few degrees around a standing pose
          wrote = true;
        } else {
          const float sensed[6] = {m.gyro[0], m.gyro[1], m.gyro[2], m.grav[0], m.grav[1], m.grav[2]};
          const uint32_t ti = micros();
          ctl.tick(target, sensed, frames);
          inferUs = static_cast<uint16_t>(min<uint32_t>(micros() - ti, 65535));
          // Parked, the four frames are one pose: tilt it. pose() only fails out of reach, which test_body_tilt.py
          // rules out; the last tilted pose then stays.
          tiltFrames = tilt.engaged();
          if (tiltFrames) {
            float parked[jp::JOINTS];
            for (int i = 0; i < jp::JOINTS; ++i) parked[i] = JoystickControl::wireDeg(i, frames[0][i]);
            tilt.pose(parked, tilted);
          }
        }
      }
      if (!wrote) {
        float deg[jp::JOINTS];
        for (int i = 0; i < jp::JOINTS; ++i)
          deg[i] = (tiltFrames ? tilted[i] : JoystickControl::wireDeg(i, frames[k][i])) + turns[i];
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
  // The IMU task finds the BNO085 (and keeps looking until it does); 3D control refuses to start until then.
  xTaskCreate(imuTask, "IMU", 4096, nullptr, 2, nullptr);
  // Above the ESP-NOW task (3): the 5 ms goal writes keep their time while packets are handled.
  xTaskCreate(controlTask, "Control3D", 6144, nullptr, 4, nullptr);
}

void packet(const float fields[6]) {
  const float x = isfinite(fields[0]) ? fields[0] : 0.0f, y = isfinite(fields[1]) ? fields[1] : 0.0f;
  const float rx = isfinite(fields[4]) ? fields[4] : 0.0f, ry = isfinite(fields[5]) ? fields[5] : 0.0f;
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
    stick.rx = constrain(rx, -1.0f, 1.0f);
    stick.ry = constrain(ry, -1.0f, 1.0f);
    stick.seq = seq;
    stick.mode = mode;
    stick.ms = now;
    if (mode == 1 || mode == 3) startReq = true, startMode = mode;
    if (mode == 0) stopReq = true;
  }
  portEXIT_CRITICAL(&lock);
}

void torqueOff() { torqueReq = true; }

}  // namespace control3d
