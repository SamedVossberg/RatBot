// Body tilt: the Xbox right stick tilts the standing body toward where it points. Stick right lowers the right side
// (roll), stick forward lowers the nose (pitch). control3d.cpp runs it in two places: standing in the GUI's pose
// (special command 13, mode 3), and in 3D control while the walking policy is parked (left stick centred).
//
// The legs move only in their own vertical plane, so a tilt is four foot depths. Each foot keeps its place along the
// body and moves up or down by its lever arm times the sine of the angle (about 66 mm along the body, 37.4 mm across),
// through the legs' closed-form kinematics (python-tools/ratbot/squro_solver.py). Before the body tilts, the robot sets
// its feet in the tilt stance (TILT_X, DEPTH): from the GUI's standing pose the front feet 10 mm back, the hind
// feet 4 mm forward, the body 5 mm lower. There each leg has the most room up and down; further out the knees run out of
// travel stretching and of clearance folding. The feet cannot slide there (friction holds them and the servos only
// strain), so they step, as in one trot stride on the spot: FL and HR lift and move, then FR and HL, each foot over its
// new place at the top of its lift (STEP_LIFT) and then straight down, while the body sinks. A foot that lifts before
// moving would bring a hind knee too close to the front leg when 3D control parks the feet close together. Going back,
// the same steps in reverse. The tilt stays inside a diamond (ROLL_MAX, NOSE_*_MAX) that python-tools/test_body_tilt.py
// checks against every gait safety margin and the joints' travel, with at least 1 deg to spare in every direction.
//
// The tilt follows the stick like a critically damped spring (OMEGA): it sets off and settles smoothly, with no
// overshoot, rather than at a constant speed with a jolt at either end.
//
// A slow IMU trim, at most TRIM_MAX, makes up for servo sag: it pulls the measured tilt to the stick's. The measured
// tilt counts from where the IMU read before the feet moved, so a sloped floor or a crooked IMU mount does not count
// as tilt, but a stance the steps left a little crooked does.
//
// No Arduino in it: test_host/test_tilt.cpp checks it on the host.
#pragma once
#include <math.h>

namespace tilt {

constexpr float DEADZONE = 0.1f;        // stick, as the left stick's; then linear to the diamond's edge
// The reachable tilt (deg): |roll| / ROLL_MAX + |pitch| / NOSE_DOWN_MAX (or NOSE_UP_MAX) <= 1.
constexpr float ROLL_MAX = 26.0f, NOSE_DOWN_MAX = 13.75f, NOSE_UP_MAX = 12.75f;
constexpr float OMEGA = 8.0f;           // rad/s: a full push is 95 % there in 0.6 s
constexpr float SLEW = 90.0f;           // deg/s, the most it ever moves
constexpr float TRIM_MAX = 3.0f;        // deg; 0 turns the IMU trim off
constexpr float TRIM_RATE = 2.0f;       // 1/s, the trim's integral gain
constexpr float DT = 0.02f;             // s per step
constexpr int EASE_STEPS = 20;          // 0.4 s between the legs' pose and the tilt stance: two 0.2 s steps
constexpr float STEP_LIFT = 8.0f;       // mm, how high a foot lifts stepping there (the slow trot's)
constexpr int HOLD_STEPS = 50;          // 1 s with the stick centred, then the legs ease back
constexpr float DEPTH = 65.0f;          // mm, ground below the servo axes in the tilt stance (standing: 70)
constexpr float TILT_X[2] = {36.0f, -16.0f};   // mm, front and hind foot x in the tilt stance (standing: Leg::x)

// The GUI's standing pose, wire degrees (FL, FR, HL, HR; elbow crank, shoulder crank): squro_gait.standing_positions.
constexpr float STANCE_DEG[8] = {51.919f, 106.98f, 51.919f, 106.98f, -42.63f, 76.426f, -42.63f, 76.426f};
constexpr float STANCE_TOLERANCE = 1.0f;   // deg: the legs count as standing that close to it

// Leg geometry (mm, deg) from squro_solver.py. Leg frame: x toward the nose, y down, the shoulder-crank axis at
// (0, 0), the elbow crank and humerus pivot at (D, 0).
constexpr float D = 19.5f, L1 = 34.87f;
struct Leg {
  float l2, footOffset, branch, mount[2];   // humerus end to foot, foot direction, IK branch, mounting pose
  float contact, x;                          // foot reference to the ground; foot x in the standing pose
};
constexpr Leg FRONT = {40.607f, -26.312f, 1.0f, {52.660f, 129.021f}, 19.1f, 45.935f};
constexpr Leg HIND = {59.4223f, 186.5385f, -1.0f, {-41.286f, 57.000f}, 1.1f, -20.334f};
constexpr float AXIS[4] = {30.5f, 30.5f, -50.0f, -50.0f};   // shoulder-crank axis ahead of the body origin (mm)
constexpr float SIDE[4] = {1.0f, -1.0f, 1.0f, -1.0f};       // +1 left
constexpr float HALF_TRACK = 37.4f;                          // mm, foot to the centre line

constexpr float DEG = 3.14159265358979f / 180.0f;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline const Leg& leg(int l) { return l < 2 ? FRONT : HIND; }
// The 360-degree equivalent of a nearest ref, so a servo never turns a full revolution.
inline float near(float a, float ref) { return a + 360.0f * roundf((ref - a) / 360.0f); }

// Foot reference (mm, leg frame) of leg l (0..3: FL FR HL HR) at wire degrees q1 (elbow crank), q2 (shoulder crank).
inline void fk(int l, float q1, float q2, float& x, float& y) {
  const Leg& g = leg(l);
  const float t1 = q2 * DEG, t2 = (q1 + g.footOffset) * DEG;
  x = D + L1 * cosf(t1) + g.l2 * cosf(t2);
  y = L1 * sinf(t1) + g.l2 * sinf(t2);
}

// Wire degrees for a foot at (x, y), on the branch the legs are built on. False when out of reach.
inline bool ik(int l, float x, float y, float& q1, float& q2) {
  const Leg& g = leg(l);
  const float vx = x - D, r = sqrtf(vx * vx + y * y);
  if (!(r > fabsf(L1 - g.l2) && r < L1 + g.l2)) return false;
  const float t1 = atan2f(y, vx) + g.branch * acosf(clampf((r * r + L1 * L1 - g.l2 * g.l2) / (2.0f * r * L1), -1, 1));
  const float ex = D + L1 * cosf(t1), ey = L1 * sinf(t1);
  q1 = near(atan2f(y - ey, x - ex) / DEG - g.footOffset, g.mount[0]);
  q2 = near(t1 / DEG, g.mount[1]);
  return true;
}

inline bool neutral(float x, float y) { return fabsf(x) <= DEADZONE && fabsf(y) <= DEADZONE; }

// Scales (roll, pitch) back onto the diamond if it lies outside. True if it had to.
inline bool clampShape(float t[2]) {
  const float s = fabsf(t[0]) / ROLL_MAX + fabsf(t[1]) / (t[1] >= 0.0f ? NOSE_DOWN_MAX : NOSE_UP_MAX);
  if (s <= 1.0f + 1e-5f) return false;   // on the edge after rounding counts as inside
  t[0] /= s;
  t[1] /= s;
  return true;
}

// Right stick (x right, y forward, -1..1) -> (roll, pitch) deg: the stick's direction, its length past the deadzone
// as the share of the diamond's edge in that direction.
inline void target(float x, float y, float out[2]) {
  x = isfinite(x) ? clampf(x, -1, 1) : 0.0f;
  y = isfinite(y) ? clampf(y, -1, 1) : 0.0f;
  const float r = sqrtf(x * x + y * y);
  out[0] = out[1] = 0.0f;
  if (neutral(x, y) || r <= DEADZONE) return;
  const float m = (fminf(r, 1.0f) - DEADZONE) / (1.0f - DEADZONE);
  out[0] = x / r * 1000.0f;   // far outside, then onto the edge
  out[1] = y / r * 1000.0f;
  clampShape(out);
  out[0] *= m;
  out[1] *= m;
}

}  // namespace tilt

class BodyTilt {
 public:
  float cmd[2] = {0, 0};        // roll, pitch (deg) the stick asks for, smoothed; roll lowers the right side, pitch the nose
  float rate[2] = {0, 0};       // cmd's rate (deg/s)
  float trim[2] = {0, 0};       // the IMU trim (deg)
  float angle[2] = {0, 0};      // the tilt the legs make: cmd plus trim, inside the diamond
  float measured[2] = {0, 0};   // the IMU's tilt since before the feet moved (deg), the last one read in the stance
  int ease = 0;                 // 0: the legs' own pose .. EASE_STEPS: the tilt stance

  void reset() { *this = BodyTilt(); }
  bool engaged() const { return ease > 0; }

  // One 20 ms step. (sx, sy): the right stick. allowed: tilting may go on (else it levels and eases back). grav: unit
  // gravity in body axes (x forward, y left, z up), fresh if the IMU is reporting.
  void step(float sx, float sy, bool allowed, const float grav[3], bool fresh) {
    using namespace tilt;
    const bool pushed = allowed && !neutral(sx, sy);
    hold = !allowed ? 0 : pushed ? HOLD_STEPS : (hold > 0 ? hold - 1 : 0);
    float want[2] = {0, 0};
    if (allowed && ease == EASE_STEPS) target(sx, sy, want);   // the feet reach the stance first
    for (int d = 0; d < 2; ++d) {
      rate[d] = clampf(rate[d] + (OMEGA * OMEGA * (want[d] - cmd[d]) - 2.0f * OMEGA * rate[d]) * DT, -SLEW, SLEW);
      cmd[d] += rate[d] * DT;
      if (fabsf(want[d] - cmd[d]) < 0.3f && fabsf(rate[d]) < 3.0f) cmd[d] = want[d], rate[d] = 0.0f;   // arrived
    }
    const bool tilted = cmd[0] != 0.0f || cmd[1] != 0.0f;
    ease = pushed || hold > 0 || tilted ? (ease < EASE_STEPS ? ease + 1 : EASE_STEPS) : (ease > 0 ? ease - 1 : 0);
    if (ease == 0) {
      trim[0] = trim[1] = 0.0f;
      based = false;
    }
    if (ease > 0 && fresh) {
      const float now[2] = {asinf(clampf(-grav[1], -1, 1)) / DEG, asinf(clampf(grav[0], -1, 1)) / DEG};
      if (!based) {   // as it stood before the feet moved
        base[0] = now[0];
        base[1] = now[1];
        based = true;
      }
    }
    if (ease == EASE_STEPS && fresh && based) {
      const float now[2] = {asinf(clampf(-grav[1], -1, 1)) / DEG, asinf(clampf(grav[0], -1, 1)) / DEG};
      float next[2], t[2];
      for (int d = 0; d < 2; ++d) {
        measured[d] = now[d] - base[d];
        next[d] = clampf(trim[d] + TRIM_RATE * DT * (cmd[d] - measured[d]), -TRIM_MAX, TRIM_MAX);
        t[d] = cmd[d] + next[d];
      }
      if (!clampShape(t)) trim[0] = next[0], trim[1] = next[1];   // no windup against the diamond's edge
    }
    const float w = weight();
    for (int d = 0; d < 2; ++d) angle[d] = cmd[d] + w * trim[d];
    clampShape(angle);
  }

  // The legs' wire degrees for now: from (the pose the legs would hold, wire degrees without whole turns) stepped toward
  // the tilt stance, then tilted. False, and out untouched, if a foot is out of reach (the host test makes sure none
  // is).
  bool pose(const float from[8], float out[8]) const {
    using namespace tilt;
    const float w = weight(), e = static_cast<float>(ease) / EASE_STEPS;
    float x[4], y[4], centre = 0.0f;
    for (int l = 0; l < 4; ++l) {
      float fx, fy;
      fk(l, from[2 * l], from[2 * l + 1], fx, fy);
      const float u = clampf(2.0f * e - (l == 0 || l == 3 ? 0.0f : 1.0f), 0.0f, 1.0f);   // this leg's step, 0..1
      const float v = clampf(2.0f * u, 0.0f, 1.0f);   // there at the top of the lift, then straight down
      x[l] = fx + v * v * (3.0f - 2.0f * v) * (TILT_X[l / 2] - fx);
      y[l] = fy + w * (DEPTH - leg(l).contact - fy) - STEP_LIFT * sinf(3.14159265f * u);
      centre += (AXIS[l] + x[l]) / 4.0f;
    }
    const float roll = sinf(angle[0] * DEG), pitch = sinf(angle[1] * DEG);
    float q[8];
    for (int l = 0; l < 4; ++l) {
      const float depth = y[l] - (AXIS[l] + x[l] - centre) * pitch + SIDE[l] * HALF_TRACK * roll;
      if (!ik(l, x[l], depth, q[2 * l], q[2 * l + 1])) return false;
    }
    for (int i = 0; i < 8; ++i) out[i] = q[i];
    return true;
  }

  float weight() const {   // smoothstep of the ease
    const float a = static_cast<float>(ease) / tilt::EASE_STEPS;
    return a * a * (3.0f - 2.0f * a);
  }

 private:
  int hold = 0;              // steps left before easing back with the stick centred
  float base[2] = {0, 0};    // the IMU's roll, pitch before the feet moved (deg)
  bool based = false;
};
