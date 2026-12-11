// 3D control: the IMU walking policy as trained in robot/rl (tasks Rat-Joystick-IMU and -v2).
//
// A port of robot/rl/tools/joystick_export.py's Controller, the reference implementation. It has no Arduino in it,
// so test_host/test_joystick.cpp checks it against the simulator's golden traces on the host:
//   c++ -std=c++17 -O2 -Wall -Wextra -I include -I test_host test_host/test_joystick.cpp -o /tmp/q8-joystick && /tmp/q8-joystick
//
// Every 20 ms (tick): the filtered command, the gait clock, the BNO085's gyro and gravity and the last correction go
// through the actor. Its correction, at most RESIDUAL rad per joint, is added to the gait reference for the four 5 ms
// frames of the next 20 ms. The reference is the ninth run's straight trot, which each side plays at vx -+ K wz on one
// clock (differential steering). Then the stick target goes through the slew filter and the clock advances, in the
// simulator's order. Stand mode (jp::GATE_FADE > 0): with stick target and command at zero for GATE_HOLD ticks the
// correction fades out over GATE_FADE ticks and the clock stops, so the legs hold still; any stick brings both back.
// It starts parked. Include it in one source file only: the actor's weights are defined in joystickPolicy.h.
#pragma once
#include <math.h>
#include <stdint.h>

#include "joystickPolicy.h"

class JoystickControl {
 public:
  float cmd[2] = {0.0f, 0.0f};   // filtered command (vx m/s, wz rad/s)
  float phase = 0.0f;            // gait clock, cycles
  float freq = jp::CLOCK[0];     // gait clock, Hz
  float units[jp::ACT] = {0};    // last applied correction, -1..1
  int level = 0;                 // stand mode: correction weight x GATE_FADE; 0 parked (clock stopped)
  float obs[jp::OBS] = {0};      // the last tick's observation and actor output
  float act[jp::ACT] = {0};

  void reset(float phase0 = 0.0f, float f0 = jp::CLOCK[0]) {
    cmd[0] = cmd[1] = 0.0f;
    phase = phase0;
    freq = f0;
    for (float& u : units) u = 0.0f;
    idle = jp::GATE_HOLD;
    level = jp::GATE_FADE > 0 ? 0 : 1;
    filled = false;
  }

  // Xbox left stick (x right, y forward, -1..1) -> target (vx m/s, wz rad/s): a rescaled deadzone per axis, a mostly
  // linear curve; pushing left turns the nose left, also when walking backward.
  static void stickTarget(float x, float y, float target[2]) {
    const float vy = shape(y);
    target[0] = vy * (vy >= 0.0f ? jp::STICK[3] : jp::STICK[4]);
    target[1] = -shape(x) * jp::STICK[5];
  }

  static bool neutral(float x, float y) { return fabsf(x) <= jp::STICK[0] && fabsf(y) <= jp::STICK[0]; }

  // One 20 ms step. target: (vx, wz) from stickTarget. imu: gyro (rad/s) and unit gravity in body axes (x forward,
  // y left, z up). frames: the joint angles (rad, wire order) for the next four 5 ms frames.
  void tick(const float target[2], const float imu[6], float frames[4][jp::JOINTS]) {
    for (int h = 0; h < jp::IMU_HISTORY; ++h)   // the first reading fills the history, as the simulator's reset
      for (int i = 0; i < 6; ++i) hist[h][i] = filled && h + 1 < jp::IMU_HISTORY ? hist[h + 1][i] : imu[i];
    filled = true;
    const float a = 2.0f * PI_F * phase;
    obs[0] = cmd[0];
    obs[1] = cmd[1];
    obs[2] = sinf(a);
    obs[3] = cosf(a);
    for (int h = 0; h < jp::IMU_HISTORY; ++h)
      for (int i = 0; i < 6; ++i) obs[4 + 6 * h + i] = hist[h][i];
    for (int i = 0; i < jp::ACT; ++i) obs[jp::OBS - jp::ACT + i] = units[i];
    policy();
    const float wz = target[1];
    const float vx = copysignf(fminf(fabsf(target[0]), fmaxf(jp::V_TOP - jp::K * fabsf(wz), 0.0f)), target[0]);
    float weight = 1.0f;
    if (jp::GATE_FADE > 0) {
      const bool still = vx == 0.0f && wz == 0.0f && cmd[0] == 0.0f && cmd[1] == 0.0f;
      idle = still ? (idle + 1 < jp::GATE_HOLD ? idle + 1 : jp::GATE_HOLD) : 0;
      level = idle >= jp::GATE_HOLD ? (level > 0 ? level - 1 : 0) : (level < jp::GATE_FADE ? level + 1 : jp::GATE_FADE);
      weight = static_cast<float>(level) / static_cast<float>(jp::GATE_FADE > 0 ? jp::GATE_FADE : 1);
    }
    const float run = level > 0 ? 1.0f : 0.0f;
    for (int i = 0; i < jp::ACT; ++i) units[i] = clampf(act[i], -1.0f, 1.0f) * weight;
    for (int k = 0; k < 4; ++k) {
      reference(phase + freq * k * jp::FRAME_DT * run, frames[k]);
      for (int i = 0; i < jp::JOINTS; ++i) frames[k][i] += jp::RESIDUAL * units[i];
      clamp(frames[k]);
    }
    // Then the stick filter and the clock, as the simulator's command manager after the physics steps.
    const float want[2] = {vx, wz};
    for (int d = 0; d < 2; ++d) {
      const float lim = jp::SLEW[d] * jp::STEP_DT;
      cmd[d] += clampf(want[d] - cmd[d], -lim, lim);
    }
    freq = fminf(jp::CLOCK[0] + jp::CLOCK[1] * (fabsf(cmd[0]) + jp::K * fabsf(cmd[1])), jp::CLOCK[2]);
    phase = fmodf(phase + freq * jp::STEP_DT * run, 1.0f);
  }

  // The reference at gait phase ph (cycles) for the current command (rad, wire order). Each side asks for its own
  // speed; the side's table speed is the one whose stride, at the shared clock, walks that fast.
  void reference(float ph, float q[jp::JOINTS]) const {
    static const int SIDE[2][4] = {{0, 1, 4, 5}, {2, 3, 6, 7}};   // left, right legs' joints in wire order
    const float f0 = jp::CLOCK[0], gain = jp::CLOCK[1], fmax = jp::CLOCK[2];
    const float x = fmodf(ph, 1.0f) * jp::PHASES;
    const int j = static_cast<int>(floorf(x)) % jp::PHASES, j1 = (j + 1) % jp::PHASES;
    const float u = x - floorf(x);
    for (int side = 0; side < 2; ++side) {
      float v = clampf(cmd[0] + (side ? 1.0f : -1.0f) * jp::K * cmd[1], jp::V_REF[0], jp::V_REF[1]);
      const float c = fabsf(v) / freq;
      const float below = c * f0 / fmaxf(1.0f - c * gain, 1e-6f);
      v = copysignf(f0 + gain * below <= fmax ? below : c * fmax, v);
      v = clampf(v, jp::REF_SPEEDS[0], jp::REF_SPEEDS[jp::SPEEDS - 1]);
      int i = 0;
      while (i < jp::SPEEDS && jp::REF_SPEEDS[i] < v) ++i;
      i = i < 1 ? 0 : (i - 1 > jp::SPEEDS - 2 ? jp::SPEEDS - 2 : i - 1);
      const float w = clampf((v - jp::REF_SPEEDS[i]) / (jp::REF_SPEEDS[i + 1] - jp::REF_SPEEDS[i]), 0.0f, 1.0f);
      for (int n = 0; n < 4; ++n) {
        const int jt = SIDE[side][n];
        const float lo = (1.0f - u) * jp::REF[i][j][jt] + u * jp::REF[i][j1][jt];
        const float hi = (1.0f - u) * jp::REF[i + 1][j][jt] + u * jp::REF[i + 1][j1][jt];
        q[jt] = (1.0f - w) * lo + w * hi;
      }
    }
  }

  // Each leg inside its travel: the shoulder in its range, then the knee linkage (elbow and shoulder) in its own.
  static void clamp(float q[jp::JOINTS]) {
    for (const auto& t : jp::TRAVEL) {
      const int e = static_cast<int>(t[0]), s = static_cast<int>(t[1]);
      q[s] = clampf(q[s], t[4], t[5]);
      const float knee = clampf(t[2] * q[e] + t[3] * q[s], t[6], t[7]);
      q[e] = (knee - t[3] * q[s]) / t[2];
    }
  }

  // Wire degrees (q8Dynamixel's goal convention, as in the GUI's frames) of joint j at angle q (rad).
  static float wireDeg(int j, float q) { return jp::WIRE_CAD_DEG[j] + jp::WIRE_SIGN[j] * q * (180.0f / PI_F); }

 private:
  static constexpr float PI_F = 3.14159265358979f;
  float hist[jp::IMU_HISTORY][6] = {};   // the last BNO085 readings, oldest first
  bool filled = false;
  int idle = jp::GATE_HOLD;               // ticks with stick target and command at zero (stand mode)

  static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

  static float shape(float a) {
    a = clampf(isfinite(a) ? a : 0.0f, -1.0f, 1.0f);
    a = copysignf(fmaxf(fabsf(a) - jp::STICK[0], 0.0f) / (1.0f - jp::STICK[0]), a);
    return jp::STICK[1] * a + jp::STICK[2] * a * a * a;
  }

  // Q16.16 integers: the C3 has no floating-point unit. 32x32-bit products into 64-bit sums, so no layer can overflow
  // (tools/joystick_header.py checks the peak activation on the golden traces: about 11 of the 32767 there is room for).
  static int32_t q16(float v) { return static_cast<int32_t>(lroundf(clampf(v, -30000.0f, 30000.0f) * 65536.0f)); }

  static void layer(const int32_t* w, const int32_t* b, const int32_t* in, int nin, int32_t* out, int nout, bool relu) {
    for (int o = 0; o < nout; ++o, w += nin) {
      int64_t acc = static_cast<int64_t>(b[o]) * 65536;
      for (int i = 0; i < nin; ++i) acc += static_cast<int64_t>(w[i]) * in[i];
      const int32_t v = static_cast<int32_t>(acc >> 16);
      out[o] = relu && v < 0 ? 0 : v;
    }
  }

  void policy() {
    int32_t x[jp::OBS], h1[jp::HID], h2[jp::HID], y[jp::ACT];
    for (int i = 0; i < jp::OBS; ++i) x[i] = q16((obs[i] - jp::OBS_MEAN[i]) * jp::OBS_SCALE[i]);
    layer(&jp::WEIGHT0[0][0], jp::BIAS0, x, jp::OBS, h1, jp::HID, true);
    layer(&jp::WEIGHT1[0][0], jp::BIAS1, h1, jp::HID, h2, jp::HID, true);
    layer(&jp::WEIGHT2[0][0], jp::BIAS2, h2, jp::HID, y, jp::ACT, false);
    for (int i = 0; i < jp::ACT; ++i) act[i] = y[i] / 65536.0f;
  }
};
