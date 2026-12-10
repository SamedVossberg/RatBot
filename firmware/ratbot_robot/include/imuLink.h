/*
  imuLink.h - The BNO085 IMU's samples and the reply that carries them.

  An Adafruit BNO085 breakout sits on the PCB's 4-pin JST-SH socket (J9),
  which is the I2C bus the MAX17043 fuel gauge also uses (SDA D4, SCL D5).
  The sensor fuses its own gyro and accelerometer: the game rotation vector
  is the attitude against gravity, with a heading that starts anywhere and
  drifts slowly. The magnetometer is left out, since the servo motors next
  to it would bend any compass heading.

  Kept free of Arduino code so the host tests can check the encoding.
*/
#ifndef imuLink_h
#define imuLink_h

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace ImuLink {

constexpr uint16_t TAG_IMU = 61005;        // after LegProbe's tags 61001-61004
constexpr uint8_t ADDRESS = 0x4A;          // Adafruit BNO085 with DI left open
// The BNO08x stretches the clock in ways the ESP32 family handles badly;
// a slow bus leaves the most room for that (see the README's IMU section).
constexpr uint32_t I2C_HZ = 100000;
constexpr uint32_t REPORT_US = 20000;      // 50 Hz for each of the three reports
constexpr uint16_t MAX_STREAM_HZ = 50;     // no faster than the reports come in
constexpr uint32_t LEASE_MS = 3000;        // a stream stops unless renewed within this
constexpr uint32_t STALE_MS = 200;         // older attitude is not marked fresh
constexpr uint32_t SILENT_MS = 1000;       // no report this long: ask for them again

// Status flags, reply slot 1.
constexpr uint16_t FOUND = 1;              // the sensor answered at ADDRESS
constexpr uint16_t FRESH = 2;              // the attitude is younger than STALE_MS

constexpr float QUAT_SCALE = 16384.0f;     // quaternion components x 2^14
constexpr float GYRO_SCALE = 1000.0f;      // mrad/s, up to +-32.7 rad/s
constexpr float ACCEL_SCALE = 100.0f;      // cm/s^2, up to +-33 g

// Latest values, all in the sensor's own axes (printed on the breakout).
struct Sample {
  float quat[4] = {1, 0, 0, 0};  // w x y z: world (z up) from sensor
  float gyro[3] = {0, 0, 0};     // rad/s, calibrated
  float accel[3] = {0, 0, 0};    // m/s^2, gravity included
  uint8_t accuracy = 0;          // 0 unreliable .. 3 high
  uint32_t quatMs = 0;           // millis() of the last attitude
};

inline uint16_t offset(float value, float scale) {
  int32_t shifted = static_cast<int32_t>(lroundf(value * scale)) + 32768;
  if (shifted < 0) shifted = 0;
  if (shifted > 65535) shifted = 65535;
  return static_cast<uint16_t>(shifted);
}

// Reply layout: tag, flags, sequence, quaternion w x y z, gyro x y z,
// accel x y z (each scaled, +32768), accuracy, attitude age in ms
// (capped at 65535), robot millis() low and high 16 bits.
inline void encode(const Sample& s, uint16_t flags, uint16_t sequence, uint32_t now,
                   uint16_t out[100]) {
  memset(out, 0, 100 * sizeof(uint16_t));
  out[0] = TAG_IMU;
  out[1] = flags;
  out[2] = sequence;
  for (int i = 0; i < 4; ++i) out[3 + i] = offset(s.quat[i], QUAT_SCALE);
  for (int i = 0; i < 3; ++i) out[7 + i] = offset(s.gyro[i], GYRO_SCALE);
  for (int i = 0; i < 3; ++i) out[10 + i] = offset(s.accel[i], ACCEL_SCALE);
  out[13] = s.accuracy;
  uint32_t age = now - s.quatMs;
  out[14] = static_cast<uint16_t>(age > 65535 ? 65535 : age);
  out[15] = static_cast<uint16_t>(now & 0xFFFF);
  out[16] = static_cast<uint16_t>(now >> 16);
}

// Roll, pitch, yaw in degrees (Z-Y-X) of a w x y z quaternion, for the USB
// read-out. Axes as the quaternion's: x forward gives roll about the nose.
inline void rollPitchYaw(const float q[4], float out[3]) {
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  const float toDeg = 57.29577951f;
  float sinPitch = 2.0f * (w * y - z * x);
  if (sinPitch > 1.0f) sinPitch = 1.0f;
  if (sinPitch < -1.0f) sinPitch = -1.0f;
  out[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * toDeg;
  out[1] = asinf(sinPitch) * toDeg;
  out[2] = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * toDeg;
}

}  // namespace ImuLink

#endif
