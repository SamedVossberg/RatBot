// Host check of the symmetry calibration's offsets and gait range (include/jointTrim.h).
//   c++ -std=c++17 -Wall -Wextra -I include test_host/test_trim.cpp -o /tmp/q8-trim && /tmp/q8-trim
#include <cassert>
#include <cmath>
#include <cstdio>

#include "jointTrim.h"

using namespace JointTrim;

static bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }

int main() {
  // Nothing calibrated: model angles go out as they are, nothing is clamped, and nothing is stored.
  Trim t;
  assert(t.valid() && !t.calibrated());
  assert(near(t.toWire(3, 107.0f), 107.0f) && near(t.clamp(3, 250.0f), 250.0f));

  // An offset goes on every goal and comes off every reading, in ticks too.
  t.offset[2] = 4.8f;
  assert(t.calibrated());
  assert(near(t.toWire(2, 81.1f), 85.9f) && near(t.toModel(2, 85.9f), 81.1f));
  assert(t.offsetTicks(2) == 55 && t.offsetTicks(0) == 0);
  t.offset[2] = -4.8f;
  assert(t.offsetTicks(2) == -55);

  // The gait range clamps on the angle's own turn: commands carrying whole turns are clamped there.
  t.low[1] = 50.0f;
  t.high[1] = 140.0f;
  assert(near(t.clamp(1, 107.0f), 107.0f));
  assert(near(t.clamp(1, 150.0f), 140.0f) && near(t.clamp(1, 40.0f), 50.0f));
  assert(near(t.clamp(1, 150.0f + 360.0f), 140.0f + 360.0f));
  assert(near(t.clamp(1, 40.0f - 720.0f), 50.0f - 720.0f));
  // One measured end: only that side is clamped, up to half a turn away.
  t.low[4] = -60.0f;
  assert(near(t.clamp(4, -70.0f), -60.0f) && near(t.clamp(4, 100.0f), 100.0f));
  assert(near(t.clamp(4, -70.0f + 360.0f), -60.0f + 360.0f));
  t.high[5] = 90.0f;
  assert(near(t.clamp(5, 95.0f), 90.0f) && near(t.clamp(5, -60.0f), -60.0f));
  assert(t.valid());

  // What the robot refuses to store: an offset a screw hole would explain, an empty or full-turn range, NaN.
  Trim bad = t;
  bad.offset[0] = 31.0f;
  assert(!bad.valid());
  bad = t;
  bad.low[1] = 140.0f;
  assert(!bad.valid());
  bad = t;
  bad.low[1] = -200.0f;
  bad.high[1] = 160.0f;
  assert(!bad.valid());
  bad = t;
  bad.offset[6] = NAN;
  assert(!bad.valid());
  bad = t;
  bad.high[7] = NAN;
  assert(!bad.valid());

  // The reply carries status, whether a calibration is in use, then offsets, lows and highs in 0.1 deg.
  uint16_t out[100];
  reply(t, OK, out);
  assert(out[0] == TAG && out[1] == OK && out[2] == 1);
  assert(out[3 + 2] == 32768 - 48 && out[11 + 1] == 32768 + 500 && out[19 + 1] == 32768 + 1400);
  assert(out[11 + 0] == 32768 - 10000 && out[19 + 0] == 32768 + 10000);

  // A commit takes the staged parts only when all three came since the last one.
  Staging staging;
  float offsets[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  float lows[8] = {-NO_LIMIT, -NO_LIMIT, -NO_LIMIT, -NO_LIMIT, -NO_LIMIT, -NO_LIMIT, -NO_LIMIT, -NO_LIMIT};
  float highs[8] = {NO_LIMIT, 120, NO_LIMIT, 120, NO_LIMIT, NO_LIMIT, NO_LIMIT, NO_LIMIT};
  staging.stage(STAGE_OFFSET, offsets);
  staging.stage(STAGE_HIGH, highs);
  assert(!staging.complete());
  staging.stage(STAGE_LOW, lows);
  assert(staging.complete() && staging.next.valid());
  assert(near(staging.next.offset[7], 8.0f) && near(staging.next.high[3], 120.0f));
  staging.reset();
  assert(!staging.complete() && !staging.next.calibrated());

  std::puts("Joint trim checks passed: offsets, turn-aware clamp, validation, reply, staging.");
  return 0;
}
