// 3D control: the robot walks and steers from the Xbox left stick with the IMU walking policy (joystickControl.h),
// on the robot itself. The laptop only sends the raw stick (special command 13, 50 Hz):
//
//   x,y,sequence,mode,rx,ry,0,0,13,0,torque;   left stick x right, y forward (-1..1); right stick rx, ry the same
//                                              mode 1 walk, 0 stop, 2 report only, 3 tilt the standing body
//
// Mode 1 from standing eases the legs into the gait (0.5 s), then the policy runs: every 20 ms the BNO085's gyro and
// gravity and the latest stick go through the actor, and every 5 ms the eight leg goals go out. With the stick centred
// the legs stand still (stand mode, joystickControl.h: the correction fades out and the gait clock stops). Mode 0 slews the
// command to zero and stops once the robot treads in place. The stick counts only after it has been centred once,
// and again after any gap. The robot stops by itself when the stick is not refreshed for LINK_STOP_MS, the IMU goes
// quiet, or torque goes off, and stops at once (holding the legs where they are) when it tips past 60 deg.
// Body tilt (bodyTilt.h): the right stick tilts the body toward where it points, from the GUI's standing pose (mode
// 3: state TILTING, until the body is level again and the legs are back in that pose) and in 3D control while the gait
// is parked. The left stick levels it first, then walks.
// Replies (TAG_JOY): state, reason, IMU readings, filtered command and timing, every 20 ms while it runs, on every
// change, and on mode 2. They carry the leg goals last written and the IMU's heading too, so the GUI's 3D view shows
// the legs, the lean and the path while the robot drives them itself. They also carry why the robot last started and
// how long ago, and the IMU's dropouts since: the IMU task enables the reports again after 200 ms without one, resets
// the BNO085 if that does not help, and after 4 s closes it and looks for it again. It also looks for a BNO085 it did
// not find, every second, freeing the I2C bus first if a device holds SDA low (a BNO085 that kept running through a
// brownout of the robot can); 3D control refuses to start (NO_IMU) until it has one.
#pragma once
#include <Arduino.h>

class q8Dynamixel;

namespace control3d {

static const uint16_t TAG_JOY = 61005;
enum State : uint8_t { OFF, EASING, WALKING, STOPPING, TILTING };
enum Reason : uint8_t {
  NONE, OPERATOR, LINK, IMU_STALE, FELL, TORQUE, NO_IMU, NO_POSE, NOT_UPRIGHT, BUSY, NO_TORQUE, NOT_STANDING
};

using Sender = void (*)(const uint16_t data[100]);

// Starts the IMU task, which finds the BNO085 (Wire must be up), and the control task. busMutex guards the servo bus:
// the control task takes it for each goal write, the ESP-NOW task for each packet it handles.
void begin(q8Dynamixel& q8, SemaphoreHandle_t busMutex, Sender send);
// A command 13 packet (q8Dynamixel::stickFields).
void packet(const float fields[6]);
// Torque went off (parseData returned 14, a lost link, forced pairing): stop without writing another goal.
void torqueOff();

}  // namespace control3d
