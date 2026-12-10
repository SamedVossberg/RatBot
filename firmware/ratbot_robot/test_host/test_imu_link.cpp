// Host-side checks of the IMU reply encoding and the USB read-out angles.
// c++ -std=c++17 -Wall -Wextra -I include test_host/test_imu_link.cpp -o /tmp/q8-imu && /tmp/q8-imu
#include <cassert>
#include <cmath>
#include <cstdio>

#include "imuLink.h"

using namespace ImuLink;

static float decoded(uint16_t value, float scale) { return (static_cast<int32_t>(value) - 32768) / scale; }

static void testLayout() {
  Sample s;
  const float half = std::sqrt(0.5f);
  s.quat[0] = half; s.quat[1] = 0; s.quat[2] = 0; s.quat[3] = -half;
  s.gyro[0] = 1.234f; s.gyro[1] = -0.5f; s.gyro[2] = 0.0f;
  s.accel[0] = 0.1f; s.accel[1] = -0.2f; s.accel[2] = 9.81f;
  s.accuracy = 3;
  s.quatMs = 70000;
  uint16_t out[100];
  for (uint16_t& v : out) v = 7;
  encode(s, FOUND | FRESH, 42, 70015, out);
  assert(out[0] == TAG_IMU);
  assert(out[1] == 3);
  assert(out[2] == 42);
  assert(std::fabs(decoded(out[3], QUAT_SCALE) - half) < 1e-4f);
  assert(out[4] == 32768 && out[5] == 32768);
  assert(std::fabs(decoded(out[6], QUAT_SCALE) + half) < 1e-4f);
  assert(std::fabs(decoded(out[7], GYRO_SCALE) - 1.234f) < 1e-3f);
  assert(std::fabs(decoded(out[8], GYRO_SCALE) + 0.5f) < 1e-3f);
  assert(std::fabs(decoded(out[12], ACCEL_SCALE) - 9.81f) < 1e-2f);
  assert(std::fabs(decoded(out[11], ACCEL_SCALE) + 0.2f) < 1e-2f);
  assert(out[13] == 3);
  assert(out[14] == 15);
  assert((out[15] | (static_cast<uint32_t>(out[16]) << 16)) == 70015);
  for (int i = 17; i < 100; ++i) assert(out[i] == 0);
}

static void testClamps() {
  Sample s;
  s.gyro[0] = 40.0f;    // beyond +-32.7 rad/s
  s.gyro[1] = -40.0f;
  s.quatMs = 0;
  uint16_t out[100];
  encode(s, 0, 0, 100000, out);
  assert(out[7] == 65535 && out[8] == 0);
  assert(out[14] == 65535);   // a sample older than 65 s still reads as old
  // A quaternion component of exactly 1 fits: 16384 + 32768.
  assert(out[3] == 49152);
}

static void testRollPitchYaw() {
  float rpy[3];
  const float identity[4] = {1, 0, 0, 0};
  rollPitchYaw(identity, rpy);
  assert(std::fabs(rpy[0]) < 1e-4f && std::fabs(rpy[1]) < 1e-4f && std::fabs(rpy[2]) < 1e-4f);
  // 30 deg about x, then 20 deg about y, then 60 deg about z (q = qz qy qx).
  const float r = 30 * M_PI / 180, p = 20 * M_PI / 180, y = 60 * M_PI / 180;
  const float cr = std::cos(r / 2), sr = std::sin(r / 2), cp = std::cos(p / 2), sp = std::sin(p / 2);
  const float cy = std::cos(y / 2), sy = std::sin(y / 2);
  const float q[4] = {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                      cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
  rollPitchYaw(q, rpy);
  assert(std::fabs(rpy[0] - 30) < 1e-3f);
  assert(std::fabs(rpy[1] - 20) < 1e-3f);
  assert(std::fabs(rpy[2] - 60) < 1e-3f);
  // Straight nose-down, with rounding that pushes sin(pitch) past 1.
  const float down[4] = {0.70711f, 0, 0.70711f, 0};
  rollPitchYaw(down, rpy);
  assert(std::fabs(rpy[1] - 90) < 1e-2f);
}

int main() {
  testLayout();
  testClamps();
  testRollPitchYaw();
  std::puts("imu link: all checks passed");
  return 0;
}
