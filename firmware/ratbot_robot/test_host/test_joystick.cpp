// Host check of the 3D-control port (include/joystickControl.h) against the simulator: the golden traces in
// test_host/joystickGolden.h (tools/joystick_header.py) are 6 s of a scripted stick in mjlab, four robots' worth of
// the first robot's observations, actions and every 5 ms joint target.
//   c++ -std=c++17 -O2 -Wall -Wextra -I include -I test_host test_host/test_joystick.cpp -o /tmp/q8-joystick && /tmp/q8-joystick
#include <cassert>
#include <cmath>
#include <cstdio>

#include "joystickControl.h"
#include "joystickGolden.h"

static float worst(float w, float a, float b) { return fmaxf(w, fabsf(a - b)); }

int main() {
  // The simulator's controller, step for step: it is given the recorded IMU readings (they carry the simulated noise
  // and delay) and stick targets, and must reproduce the commands, gait clock, actions and joint targets.
  JoystickControl c;
  c.reset(golden::PHASE0, golden::F0);
  float obs = 0, act = 0, frame = 0;
  for (int s = 0; s < golden::STEPS; ++s) {
    float imu[6], frames[4][jp::JOINTS];
    for (int i = 0; i < 6; ++i) imu[i] = golden::OBS[s][4 + i];
    c.tick(golden::STICK[s], imu, frames);
    for (int i = 0; i < jp::OBS; ++i) obs = worst(obs, c.obs[i], golden::OBS[s][i]);
    for (int i = 0; i < jp::ACT; ++i) act = worst(act, c.act[i], golden::ACTIONS[s][i]);
    for (int k = 0; k < 4; ++k)
      for (int i = 0; i < jp::JOINTS; ++i) frame = worst(frame, frames[k][i], golden::FRAMES[s][k][i]);
  }
  printf("golden traces, %d steps: worst observation %.1e, action %.1e, joint target %.1e rad (%.3f deg)\n",
         golden::STEPS, obs, act, frame, frame * 57.29578f);
  // A servo tick is 0.088 deg (1.5e-3 rad); the integer actor differs from the float one by about 2e-4.
  assert(obs < 1e-3f && act < 1e-3f && frame < 2e-4f);

  // Stick: deadzone, full forward, full back, and left turns the nose left (+wz).
  float t[2];
  JoystickControl::stickTarget(0.08f, -0.09f, t);
  assert(t[0] == 0.0f && t[1] == 0.0f);
  JoystickControl::stickTarget(0.0f, 1.0f, t);
  assert(fabsf(t[0] - jp::STICK[3]) < 1e-6f && t[1] == 0.0f);
  JoystickControl::stickTarget(0.0f, -1.0f, t);
  assert(fabsf(t[0] + jp::STICK[4]) < 1e-6f);
  JoystickControl::stickTarget(-1.0f, 0.0f, t);
  assert(fabsf(t[1] - jp::STICK[5]) < 1e-6f);
  JoystickControl::stickTarget(NAN, 7.0f, t);   // garbage off the radio: no turn, at most full stick
  assert(t[1] == 0.0f && fabsf(t[0] - jp::STICK[3]) < 1e-6f);
  assert(JoystickControl::neutral(0.05f, -0.1f) && !JoystickControl::neutral(0.0f, 0.2f));

  // The stance (all joints 0) is the CAD pose, and stays where it is; a leg reaching past its travel is pulled in.
  float q[jp::JOINTS] = {0};
  JoystickControl::clamp(q);
  for (int i = 0; i < jp::JOINTS; ++i) {
    assert(q[i] == 0.0f);
    assert(JoystickControl::wireDeg(i, 0.0f) == jp::WIRE_CAD_DEG[i]);
  }
  for (float& v : q) v = 3.0f;
  JoystickControl::clamp(q);
  for (const auto& tr : jp::TRAVEL) {
    const int e = static_cast<int>(tr[0]), s = static_cast<int>(tr[1]);
    assert(q[s] <= tr[5] + 1e-6f);
    const float knee = tr[2] * q[e] + tr[3] * q[s];
    assert(knee >= tr[6] - 1e-5f && knee <= tr[7] + 1e-5f);
  }

  // Standing still: zero command, the reference treads in place by a few degrees around a fixed pose.
  JoystickControl idle;
  float lo[jp::JOINTS], hi[jp::JOINTS];
  for (int i = 0; i < jp::JOINTS; ++i) lo[i] = 1e9f, hi[i] = -1e9f;
  for (int n = 0; n < 64; ++n) {
    idle.reference(n / 64.0f, q);
    for (int i = 0; i < jp::JOINTS; ++i) lo[i] = fminf(lo[i], q[i]), hi[i] = fmaxf(hi[i], q[i]);
  }
  for (int i = 0; i < jp::JOINTS; ++i) assert(hi[i] - lo[i] < 0.1f);
  printf("all checks passed\n");
  return 0;
}
