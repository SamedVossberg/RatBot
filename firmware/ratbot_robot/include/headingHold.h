// Heading hold for 3D control: walking with the stick's turn axis centred, the robot holds its heading from the
// BNO085's game rotation vector instead of drifting. The policy only sees the turn rate, so nothing else brings a
// drifted heading back.
// In simulation (robot/rl, Rat-Joystick-IMU-v2 update 4500, 128 robots, 3.2 s after a turn) the heading drifted 10.7
// deg on flat ground and 17.8 deg up a 10 deg slope; with this hold 0.9 and 3.8 deg, and a turn ends where the operator
// left it. Up the slope 25 instead of 18 of 128 fell: held robots keep to the steeper line (9.5 vs 9.1 deg), and the
// policy was not trained with the hold.
//
// It only writes the turn of the stick target (JoystickControl::stickTarget) before JoystickControl::tick, so the
// policy gets an ordinary turn command. Off while standing (stand mode still parks), while the operator turns, and
// until the turn command has died down after a turn, so it holds the heading the robot ends the turn with. No Arduino
// in it: test_host/test_joystick.cpp checks it.
#pragma once
#include <math.h>

namespace heading {

constexpr float GAIN = 2.0f;       // rad/s of turn per rad of heading error; 0 turns the hold off
constexpr float MAX = 0.5f;        // rad/s, the most the hold asks for
constexpr float SETTLED = 0.05f;   // rad/s: a turn has ended once the filtered turn command is below this

struct Hold {
  bool engaged = false;
  float heading = 0.0f;   // rad, the heading it holds
  float error = 0.0f;     // rad, held minus measured heading at the last tick (0 when not engaged)

  void reset() { engaged = false, error = 0.0f; }

  // One 20 ms tick, before JoystickControl::tick. target: the stick's (vx m/s, wz rad/s), whose turn it sets while
  // engaged; cmd: the filtered command (JoystickControl::cmd); yaw: the latest heading (Imu::heading in control3d.cpp,
  // rad, left positive).
  void step(float target[2], const float cmd[2], float yaw) {
    const bool walking = GAIN > 0.0f && target[0] != 0.0f && target[1] == 0.0f;
    if (!walking) {
      reset();
      return;
    }
    if (!engaged && fabsf(cmd[1]) < SETTLED) engaged = true, heading = yaw;
    if (!engaged) return;
    error = remainderf(heading - yaw, 2.0f * 3.14159265f);   // -pi..pi: the short way round
    target[1] = fminf(fmaxf(GAIN * error, -MAX), MAX);
  }
};

}  // namespace heading
