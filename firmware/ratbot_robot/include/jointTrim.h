/*
  jointTrim.h - Per-joint offsets and the shared left/right gait range (symmetry calibration).

  Legs bent a little, or cranks keyed a little apart, make the same command put a left and a right leg in different
  places, so the robot stands and walks crooked. The GUI's symmetry calibration (python-tools/ratbot/
  symmetry_calibration.py) sweeps every leg joint to its stops from the standing pose, lines each left/right pair up
  on its tighter stop and gives both sides the narrower range. The result is kept here, on the robot, so it applies to
  every leg command, whichever side sends it:

  - offset[j], deg: wire = model + offset. Added to every leg goal the robot writes (q8Dynamixel) and taken off every
    leg position it reports (telemetry, probes, recordings), so the GUI and 3D control keep working in model angles.
  - low[j], high[j], deg, model angles: the shared range. Only gait motion is clamped to it: 3D control's frames on the
    robot (q8Dynamixel::writeDegrees) and the GUI's trot (espnow.limit). The range was measured from the standing pose
    with each partner joint held there; sitting, rearing, standing up and the jumps reach poses it says nothing about,
    so they are not clamped.

  Commands may carry whole turns (espnow.set_turn_offsets, control3d's turns), so the clamp acts on the angle within
  its turn. Header-only, so the host tests can check it.
*/
#ifndef jointTrim_h
#define jointTrim_h

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace JointTrim {

constexpr uint8_t JOINTS = 8;
constexpr float NO_LIMIT = 1000.0f;     // deg; a range end that was not measured
constexpr float MAX_OFFSET = 30.0f;     // deg; further apart than this is a crank a screw hole off, not a bent part
constexpr uint16_t TAG = 61006;         // reply to special command 15
constexpr float TICKS_PER_DEG = 4096.0f / 360.0f;
constexpr float SCALE = 10.0f;          // reply values in 0.1 deg

// Special command 15: its 10th field says what the eight values are or what to do.
enum Kind : uint8_t { STAGE_OFFSET = 0, STAGE_LOW = 1, STAGE_HIGH = 2, COMMIT = 3, QUERY = 4, CLEAR = 5 };
enum Status : uint16_t { OK = 0, REFUSED_TORQUE = 1, INVALID = 2, SAVE_FAILED = 3, INCOMPLETE = 4 };

struct Trim {
  float offset[JOINTS];
  float low[JOINTS];
  float high[JOINTS];

  Trim() { clear(); }

  void clear() {
    for (uint8_t j = 0; j < JOINTS; ++j) {
      offset[j] = 0.0f;
      low[j] = -NO_LIMIT;
      high[j] = NO_LIMIT;
    }
  }

  // Offsets within MAX_OFFSET; every range end measured (inside NO_LIMIT) or not (at it), and a measured range
  // non-empty and less than a turn wide. NaN fails every comparison, so it fails here too.
  bool valid() const {
    for (uint8_t j = 0; j < JOINTS; ++j) {
      if (!(offset[j] >= -MAX_OFFSET && offset[j] <= MAX_OFFSET)) return false;
      if (!(low[j] >= -NO_LIMIT && high[j] <= NO_LIMIT && low[j] < high[j])) return false;
      if (low[j] > -NO_LIMIT && high[j] < NO_LIMIT && !(high[j] - low[j] < 360.0f)) return false;
    }
    return true;
  }

  bool calibrated() const {
    for (uint8_t j = 0; j < JOINTS; ++j) {
      if (offset[j] != 0.0f || low[j] > -NO_LIMIT || high[j] < NO_LIMIT) return true;
    }
    return false;
  }

  float toWire(uint8_t j, float model) const { return model + offset[j]; }
  float toModel(uint8_t j, float wire) const { return wire - offset[j]; }
  int32_t offsetTicks(uint8_t j) const { return static_cast<int32_t>(lroundf(offset[j] * TICKS_PER_DEG)); }

  // A model angle (whole turns allowed) clamped to the shared range on its own turn: the turn is taken around the
  // range's middle, or with one end measured a quarter turn inside it, so an angle a little past an end is clamped.
  float clamp(uint8_t j, float model) const {
    const bool lo = low[j] > -NO_LIMIT, hi = high[j] < NO_LIMIT;
    if (!lo && !hi) return model;
    const float centre = lo && hi ? 0.5f * (low[j] + high[j]) : lo ? low[j] + 90.0f : high[j] - 90.0f;
    const float turn = 360.0f * roundf((model - centre) / 360.0f);
    float local = model - turn;
    if (lo && local < low[j]) local = low[j];
    if (hi && local > high[j]) local = high[j];
    return local + turn;
  }
};

inline uint16_t encode(float deg) {
  float shifted = roundf(deg * SCALE) + 32768.0f;
  if (!(shifted >= 0.0f)) shifted = 0.0f;
  if (shifted > 65535.0f) shifted = 65535.0f;
  return static_cast<uint16_t>(shifted);
}

// Reply: tag, status, 1 if a calibration is in use, then offset[8], low[8], high[8], each deg * SCALE + 32768.
inline void reply(const Trim& t, uint16_t status, uint16_t out[100]) {
  memset(out, 0, 100 * sizeof(uint16_t));
  out[0] = TAG;
  out[1] = status;
  out[2] = t.calibrated() ? 1 : 0;
  for (uint8_t j = 0; j < JOINTS; ++j) {
    out[3 + j] = encode(t.offset[j]);
    out[11 + j] = encode(t.low[j]);
    out[19 + j] = encode(t.high[j]);
  }
}

// The three staged parts of a new calibration, gathered over three packets: a commit takes them only when all three
// arrived since the last one, so a lost packet cannot mix an old part into a new calibration.
struct Staging {
  Trim next;
  uint8_t parts = 0;

  void stage(uint8_t kind, const float values[JOINTS]) {
    float* into = kind == STAGE_OFFSET ? next.offset : kind == STAGE_LOW ? next.low : next.high;
    memcpy(into, values, JOINTS * sizeof(float));
    parts |= static_cast<uint8_t>(1u << kind);
  }
  bool complete() const { return parts == 0x7; }
  void reset() { parts = 0; next.clear(); }
};

}  // namespace JointTrim

#endif
