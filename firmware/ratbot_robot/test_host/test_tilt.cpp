// Host check of the body tilt (include/bodyTilt.h): kinematics, the stick, the ease in and out, the IMU trim, and that
// every pose it can send keeps the joints inside their travel. With "dump" it prints those poses instead (wire degrees,
// one per line) for python-tools/test_body_tilt.py, which checks them against the gait safety margins.
//   c++ -std=c++17 -O2 -Wall -Wextra -I include test_host/test_tilt.cpp -o /tmp/q8-tilt && /tmp/q8-tilt
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "bodyTilt.h"
#include "joystickControl.h"

using namespace tilt;

static const float LEVEL[3] = {0.0f, 0.0f, -1.0f};
static const float PI_F = 3.14159265358979f;

// 3D control's parked poses: the zero-speed reference at each of its phases (wire degrees).
static void parked(int phase, float out[8]) {
  JoystickControl c;
  c.reset();
  float q[jp::JOINTS];
  c.reference(static_cast<float>(phase) / jp::PHASES, q);
  JoystickControl::clamp(q);
  for (int i = 0; i < 8; ++i) out[i] = JoystickControl::wireDeg(i, q[i]);
}

// The diamond's edge (deg from level) in the direction a (rad; 0 lowers the right side, pi/2 the nose).
static float edge(float a) {
  float t[2] = {cosf(a) * 1000.0f, sinf(a) * 1000.0f};
  clampShape(t);
  return sqrtf(t[0] * t[0] + t[1] * t[1]);
}

// Every pose worth checking, through f(pose): the tilt stance tilted to the diamond's edge and 1 deg past it in
// 180 directions (and inside it), then the ease from each parked phase and from the standing pose with the most trim
// that can still be fading out.
template <class F>
static void poses(F f) {
  BodyTilt t;
  float q[8];
  t.ease = EASE_STEPS;
  for (int n = 0; n < 180; ++n) {
    const float a = n * 2.0f * PI_F / 180.0f;
    for (float r : {0.25f, 0.5f, 0.75f, 1.0f, -1.0f}) {
      const float deg = r > 0 ? r * edge(a) : edge(a) + 1.0f;   // -1: a degree past the edge
      t.angle[0] = deg * cosf(a);
      t.angle[1] = deg * sinf(a);
      assert(t.pose(STANCE_DEG, q));
      f(q);
    }
  }
  for (int p = -1; p < jp::PHASES; ++p) {
    float from[8];
    if (p < 0) memcpy(from, STANCE_DEG, sizeof(from));
    else parked(p, from);
    for (int e = 1; e < EASE_STEPS; ++e) {
      t.ease = e;
      for (int n = 0; n < 9; ++n) {
        const float a = n * PI_F / 4.0f, deg = n < 8 ? (TRIM_MAX + 1.0f) * t.weight() : 0.0f;
        t.angle[0] = deg * cosf(a);
        t.angle[1] = deg * sinf(a);
        assert(t.pose(from, q));
        f(q);
      }
    }
  }
}

static bool inTravel(const float wire[8]) {
  float q[jp::JOINTS], c[jp::JOINTS];
  for (int i = 0; i < jp::JOINTS; ++i) q[i] = c[i] = (wire[i] - jp::WIRE_CAD_DEG[i]) * jp::WIRE_SIGN[i] * PI_F / 180.0f;
  JoystickControl::clamp(c);
  for (int i = 0; i < jp::JOINTS; ++i)
    if (fabsf(c[i] - q[i]) > 1e-5f) return false;
  return true;
}

// A body that makes only part of the tilt (servo sag), on a floor sloping `slope` deg nose down, with the IMU's sign
// `sign` (-1: mounted the wrong way round). Returns the last measured tilt.
static BodyTilt settle(float sx, float sy, float sag, float slope, float sign, int steps) {
  BodyTilt t;
  for (int n = 0; n < steps; ++n) {
    const float r = sign * sag * t.angle[0] * PI_F / 180.0f, p = sign * (sag * t.angle[1] + slope) * PI_F / 180.0f;
    const float g[3] = {sinf(p), -sinf(r) * cosf(p), -cosf(r) * cosf(p)};
    t.step(sx, sy, true, g, true);
    float s[2] = {t.angle[0], t.angle[1]};
    assert(!clampShape(s));                                    // never outside the diamond
    assert(fabsf(t.trim[0]) <= TRIM_MAX + 1e-5f && fabsf(t.trim[1]) <= TRIM_MAX + 1e-5f);
  }
  return t;
}

int main(int argc, char** argv) {
  if (argc > 1 && strcmp(argv[1], "dump") == 0) {
    poses([](const float q[8]) {
      for (int i = 0; i < 8; ++i) printf(i ? " %.4f" : "%.4f", q[i]);
      printf("\n");
    });
    return 0;
  }

  // Kinematics: the standing pose's feet, and IK(FK) gives the pose back, there and in every parked phase.
  float x, y, q1, q2;
  for (int l = 0; l < 4; ++l) {
    fk(l, STANCE_DEG[2 * l], STANCE_DEG[2 * l + 1], x, y);
    assert(fabsf(x - leg(l).x) < 0.01f && fabsf(y - (70.0f - leg(l).contact)) < 0.01f);
  }
  float worstTrip = 0.0f;
  for (int p = -1; p < jp::PHASES; ++p) {
    float q[8];
    if (p < 0) memcpy(q, STANCE_DEG, sizeof(q));
    else parked(p, q);
    for (int l = 0; l < 4; ++l) {
      fk(l, q[2 * l], q[2 * l + 1], x, y);
      assert(ik(l, x, y, q1, q2));
      worstTrip = fmaxf(worstTrip, fmaxf(fabsf(q1 - q[2 * l]), fabsf(q2 - q[2 * l + 1])));
    }
  }
  assert(worstTrip < 2e-3f);
  assert(!ik(0, 200.0f, 0.0f, q1, q2));   // out of reach

  // Stick: deadzone, full right / forward / back reach the diamond's corners, diagonals its edge, garbage nothing.
  float a[2];
  target(0.08f, -0.09f, a);
  assert(a[0] == 0.0f && a[1] == 0.0f);
  target(1.0f, 0.0f, a);
  assert(fabsf(a[0] - ROLL_MAX) < 1e-4f && fabsf(a[1]) < 1e-4f);
  target(0.0f, 1.0f, a);
  assert(fabsf(a[1] - NOSE_DOWN_MAX) < 1e-4f);
  target(0.0f, -1.0f, a);
  assert(fabsf(a[1] + NOSE_UP_MAX) < 1e-4f);
  target(-0.8f, 0.8f, a);
  assert(a[0] < 0.0f && a[1] > 0.0f && fabsf(-a[0] / ROLL_MAX + a[1] / NOSE_DOWN_MAX - 1.0f) < 1e-4f);
  target(0.0f, 0.55f, a);
  assert(fabsf(a[1] - 0.5f * NOSE_DOWN_MAX) < 1e-4f);
  target(NAN, 7.0f, a);
  assert(a[0] == 0.0f && fabsf(a[1] - NOSE_DOWN_MAX) < 1e-4f);

  // Geometry: roll lowers the right feet, pitch the front ones, by the lever arm times the sine.
  BodyTilt t;
  float q[8], depth[4];
  t.ease = EASE_STEPS;
  t.angle[0] = 10.0f;
  assert(t.pose(STANCE_DEG, q));
  for (int l = 0; l < 4; ++l) fk(l, q[2 * l], q[2 * l + 1], x, depth[l]);
  assert(depth[1] < depth[0] && depth[3] < depth[2]);
  assert(fabsf((depth[0] - depth[1]) / (2.0f * HALF_TRACK) - sinf(10.0f * PI_F / 180.0f)) < 1e-4f);
  t.angle[0] = 0.0f;
  t.angle[1] = 8.0f;
  assert(t.pose(STANCE_DEG, q));
  for (int l = 0; l < 4; ++l) fk(l, q[2 * l], q[2 * l + 1], x, depth[l]);
  assert(depth[0] < depth[2] && fabsf(depth[0] - depth[1]) < 1e-3f);
  t.angle[1] = 0.0f;
  assert(t.pose(STANCE_DEG, q));
  for (int l = 0; l < 4; ++l) {
    fk(l, q[2 * l], q[2 * l + 1], x, y);
    assert(fabsf(y + leg(l).contact - DEPTH) < 1e-3f && fabsf(x - TILT_X[l / 2]) < 1e-3f);   // level, in the stance
  }

  // From standing: the feet reach the stance (0.5 s) before the body tilts. Then it sets off gently, speeds up and
  // settles without overshoot: 95 % there in about 0.6 s, the rest soon after.
  t.reset();
  for (int n = 1; n <= EASE_STEPS; ++n) {
    t.step(1.0f, 0.0f, true, LEVEL, false);
    assert(t.ease == n && t.cmd[0] == 0.0f);
  }
  int n = 0, peak = 0;
  float last = 0.0f, fastest = 0.0f;
  while (t.cmd[0] < 0.95f * ROLL_MAX && n < 100) {
    t.step(1.0f, 0.0f, true, LEVEL, false);
    const float moved = t.cmd[0] - last;
    if (n == 0) assert(moved < 0.2f * ROLL_MAX * OMEGA * DT);   // a gentle start
    if (moved > fastest) fastest = moved, peak = n;
    last = t.cmd[0];
    ++n;
  }
  assert(n >= 27 && n <= 33 && peak >= 3 && peak <= 8 && fastest <= SLEW * DT + 1e-4f);
  for (int k = 0; k < 60; ++k) {
    t.step(1.0f, 0.0f, true, LEVEL, false);
    assert(t.cmd[0] <= ROLL_MAX + 1e-4f);                       // no overshoot
  }
  assert(fabsf(t.cmd[0] - ROLL_MAX) < 1e-4f && t.rate[0] == 0.0f);   // arrived
  // Let go: level in about a second, the stance held until then and for HOLD_STEPS from the release, then 0.5 s back.
  int levelled = -1;
  for (n = 0; t.engaged(); ++n) {
    t.step(0.0f, 0.0f, true, LEVEL, false);
    if (levelled < 0 && t.cmd[0] == 0.0f) levelled = n;
    assert(t.cmd[0] >= 0.0f && (levelled < 0 || n >= HOLD_STEPS - 1 || t.ease == EASE_STEPS));
  }
  assert(levelled >= 35 && levelled <= 60 && n == (levelled > HOLD_STEPS - 1 ? levelled : HOLD_STEPS - 1) + EASE_STEPS);
  assert(t.angle[0] == 0.0f && t.angle[1] == 0.0f);
  // A quick push again within the hold does not ease out and back in.
  t.reset();
  for (n = 0; n < EASE_STEPS; ++n) t.step(0.0f, 1.0f, true, LEVEL, false);
  for (n = 0; n < 30; ++n) t.step(0.0f, 0.0f, true, LEVEL, false);
  t.step(0.0f, 1.0f, true, LEVEL, false);
  assert(t.ease == EASE_STEPS && t.cmd[1] > 0.0f);
  // Not allowed (left stick, stop, stick or IMU lost): no hold, it levels and eases back at once.
  for (n = 0; n < 40; ++n) t.step(0.0f, 1.0f, true, LEVEL, false);
  for (n = 0; t.engaged(); ++n) t.step(0.0f, 1.0f, false, LEVEL, false);
  assert(n <= 60 + EASE_STEPS);
  // The first step of the ease moves a parked pose no faster than a trot swings. Stepping to the stance, a foot is
  // either on the ground or its pair is: FL with HR first, FR with HL after.
  float from[8], out[8];
  parked(17, from);
  t.reset();
  t.step(0.5f, 0.5f, true, LEVEL, false);
  assert(t.ease == 1 && t.pose(from, out));
  for (int i = 0; i < 8; ++i) assert(fabsf(out[i] - from[i]) < 4.0f);
  for (int e = 1; e < EASE_STEPS; ++e) {
    t.ease = e;
    t.angle[0] = t.angle[1] = 0.0f;
    assert(t.pose(STANCE_DEG, out));
    float lift[4];
    for (int l = 0; l < 4; ++l) {
      fk(l, out[2 * l], out[2 * l + 1], x, y);
      const float w = t.weight();
      lift[l] = (70.0f + w * (DEPTH - 70.0f)) - (y + leg(l).contact);   // above the floor the body sinks to
    }
    assert(fabsf(lift[0] - lift[3]) < 1e-3f && fabsf(lift[1] - lift[2]) < 1e-3f);
    assert(lift[0] < 1e-3f || lift[1] < 1e-3f);
    assert(fmaxf(lift[0], lift[1]) <= STEP_LIFT + 1e-3f);
  }

  // IMU trim: servos making 80 % of the tilt end up at the asked tilt; on a sloped floor too.
  BodyTilt s = settle(0.5f, 0.0f, 0.8f, 0.0f, 1.0f, 300);
  assert(fabsf(s.measured[0] - s.cmd[0]) < 0.05f && fabsf(s.measured[1]) < 0.05f);
  assert(fabsf(s.trim[0] - 0.25f * s.cmd[0]) < 0.05f);
  BodyTilt sloped = settle(0.5f, 0.0f, 0.8f, 4.0f, 1.0f, 300);
  assert(fabsf(sloped.trim[0] - s.trim[0]) < 0.1f && fabsf(sloped.trim[1]) < 0.1f);
  // An IMU mounted the wrong way round: the trim runs away, but only to TRIM_MAX or the diamond's edge, whichever
  // comes first (settle checks both every step).
  BodyTilt wrong = settle(0.3f, 0.0f, 1.0f, 0.0f, -1.0f, 300);
  assert(fabsf(wrong.trim[0] - TRIM_MAX) < 1e-4f);
  wrong = settle(0.5f, 0.5f, 1.0f, 0.0f, -1.0f, 300);
  assert(wrong.trim[0] > 0.5f && fabsf(wrong.angle[0] / ROLL_MAX + wrong.angle[1] / NOSE_DOWN_MAX - 1.0f) < 0.02f);
  // At the edge with sagging servos the trim does not wind up: let go, and it is level again within a step of the cmd.
  BodyTilt full = settle(1.0f, 0.0f, 0.8f, 0.0f, 1.0f, 300);
  assert(fabsf(full.angle[0] - ROLL_MAX) < 1e-3f);
  settle(0.0f, -1.0f, 0.7f, 0.0f, 1.0f, 300);

  // Every pose it can send keeps the joints inside their travel, 1 deg past the diamond's edge included.
  int count = 0, outside = 0;
  poses([&](const float p[8]) {
    ++count;
    outside += !inTravel(p);
  });
  printf("body tilt: IK round trip %.1e deg, trim %.2f deg for 80 %% servos, %d poses, %d outside the travel\n",
         worstTrip, s.trim[0], count, outside);
  assert(outside == 0);
  return 0;
}
