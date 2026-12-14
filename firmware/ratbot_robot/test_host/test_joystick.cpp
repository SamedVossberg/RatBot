// Host check of the 3D-control port (include/joystickControl.h) against the simulator: the golden traces in
// test_host/joystickGolden.h (tools/joystick_header.py) are 6 s of a scripted stick in mjlab, four robots' worth of
// the first robot's observations, actions and every 5 ms joint target.
//   c++ -std=c++17 -O2 -Wall -Wextra -I include -I test_host test_host/test_joystick.cpp -o /tmp/q8-joystick && /tmp/q8-joystick
#include <cassert>
#include <cmath>
#include <cstdio>

#include "headingHold.h"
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
    for (int i = 0; i < 6; ++i) imu[i] = golden::OBS[s][jp::OBS - jp::ACT - 6 + i];   // the newest reading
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

  // Stand mode: parked from the start with the stick centred (frames do not move, no correction), back within
  // GATE_FADE ticks of a stick, parked again GATE_HOLD + GATE_FADE ticks after the command reaches zero.
  if (jp::GATE_FADE > 0) {
    JoystickControl st;
    st.reset(0.3f);
    const float zero[2] = {0.0f, 0.0f}, walk[2] = {0.3f, 0.0f}, tilt[6] = {0.4f, -0.3f, 0.2f, 0.1f, 0.0f, -0.99f};
    float f0[4][jp::JOINTS], f1[4][jp::JOINTS];
    st.tick(zero, tilt, f0);
    for (int n = 0; n < 40; ++n) st.tick(zero, tilt, f1);
    for (int k = 0; k < 4; ++k)
      for (int i = 0; i < jp::JOINTS; ++i) assert(f1[k][i] == f0[0][i]);
    assert(st.level == 0 && st.phase == 0.3f);
    for (int n = 0; n < jp::GATE_FADE; ++n) st.tick(walk, tilt, f1);
    assert(st.level == jp::GATE_FADE && st.phase != 0.3f);
    int n = 0;
    while (st.level > 0 && n < 500) st.tick(zero, tilt, f1), ++n;
    assert(st.level == 0 && st.cmd[0] == 0.0f);
    printf("stand mode: parked %d ticks after the stick centred\n", n);
  }
  // Heading hold.
  {
    heading::Hold hd;
    const float still[2] = {0.0f, 0.0f}, turning[2] = {0.0f, 0.6f}, settled[2] = {0.0f, 0.01f};
    float tg[2] = {0.3f, 0.0f};
    hd.step(tg, still, 1.0f);              // walking off with the turn axis centred: holds the yaw it starts at
    assert(hd.engaged && tg[1] == 0.0f);
    tg[1] = 0.0f;
    hd.step(tg, still, 0.9f);              // drifted right by 0.1 rad: turns left
    assert(fabsf(tg[1] - heading::GAIN * 0.1f) < 1e-5f);
    tg[1] = 0.0f;
    hd.step(tg, still, -0.5f);             // far off: at most MAX
    assert(tg[1] == heading::MAX);
    hd.heading = 3.1f;
    tg[1] = 0.0f;
    hd.step(tg, still, -3.1f);             // across +-pi: the short way (0.08 rad right), not 6.2 rad left
    assert(tg[1] < 0.0f && tg[1] > -0.2f);
    float steer[2] = {0.3f, -0.4f};
    hd.step(steer, still, 0.0f);           // the operator turns: off, the stick's turn untouched
    assert(!hd.engaged && steer[1] == -0.4f);
    tg[1] = 0.0f;
    hd.step(tg, turning, 0.2f);            // the turn command still dying down: not yet
    assert(!hd.engaged && tg[1] == 0.0f);
    hd.step(tg, settled, 0.25f);           // died down: holds the heading the turn ended with
    assert(hd.engaged && hd.heading == 0.25f && tg[1] == 0.0f);
    float stop[2] = {0.0f, 0.0f};
    hd.step(stop, still, 1.0f);            // stick centred: off, so stand mode can park
    assert(!hd.engaged && stop[1] == 0.0f);
    printf("heading hold: checks passed\n");
  }
  printf("all checks passed\n");
  return 0;
}
