# RatBot python-tools

Python control software for the RatBot quadruped, based on the Q8bot python-tools.

## Quick Start

See [Software Setup](../docs/instructions/software_setup.md) for details on running from source.

With the Pygame window focused, press **P** to toggle a static sitting pose:
the front legs extend and the rear legs crouch over one second. Press **P**
again to return to the selected gait's resting position. Holding P does not
repeat the toggle. Walking and other motion routines are paused while sitting;
**B** (battery) and **Esc** (exit and release torque) still work.
The pose heights and transition duration are in `ratbot/sitting_pose.py`.
The sitting targets are 60 mm at the front and 20 mm at the rear. These are
foot distances from the leg mounts in the kinematic model.

Press **U** to enter and hold a static rearing position. It uses the greeting's
entry waypoints but holds both forelegs still in the final stance, without
waving. Press **U** again to lower back to the selected gait. Entry takes about
3.7 seconds; lowering takes about 6.4 seconds. Lowering first extends the front
legs to a 60 mm support target over 2 seconds, keeping the rear targets fixed.
After a 0.2 second pause, the rear legs move to the selected gait over 2.5 seconds
while the fronts stay extended. After another 0.2 second pause, all legs settle
into that gait's resting position over 1.5 seconds. These are timed transitions,
without ground-contact sensing. The GUI displays each phase and remains responsive during
both transitions. **B** and **Esc** work throughout. Return from a static pose
before entering the other one (**P** for sitting, **U** for rearing).

The rearward adjustment subtracts 13 degrees from both rear joint angles
of the greeting support stance, giving rear pairs `[37, 62]` and fixed front
pairs `[-45, 45]`. `REARWARD_ANGLE_OFFSET` in `ratbot/rearing_pose.py` is the tuning
parameter. Balance depends on payload mass/location and floor contact: the
geometry tests do not establish that a weighted robot can hold this pose.
Support the chassis during the first physical trial. No feedback balancing is
implemented; the preview's body angle is illustrative.

On startup the GUI detects which legs are fitted before anything moves: lift
the robot so the legs hang free and press Enter. Each joint is swept gently to
its stop and back, and the stops are matched against recordings; the first time,
pick the fitted design and press R twice to record it (this replaces any
earlier recording of that design). `--legs Q8` or
`--legs BIOMIMETIC` skips detection. Biomimetic legs start released: set the
robot on its feet and press **T** to stand up, **T** again to crouch. See
[Leg designs](docs/leg_designs.md) for how the sweeps are kept safe.

### Xbox controller

Pair the controller with the laptop (Bluetooth or USB) before starting the
GUI; it is picked up at startup. The controls panel then lists each action's
controller button next to its key, and the keys keep working. With the
biomimetic legs:

| Controller | Key | Action |
|---|---|---|
| Left stick | W/A/S/D, Q/E | Walk and steer: the selected gait while standing, and in 3D control what the steering knob does |
| Right stick | | Tilt the body toward where the stick points, while standing: up to 26° sideways, 13° forward or back (see [Tilting the body](#tilting-the-body-right-stick)) |
| **LT** / **RT** | Left / Right | Turn the head left / right while held, also in 3D control |
| **A** | T | Stand up / lie down |
| **B** | F | Get up after a fall |
| **X** | J | Jump (P gain 400) |
| **Y** | U | Rear up / lower |
| **RB** | I | Switch 3D control on / off (it stays on until pressed again) |
| **LB** | G | Trots / learned gaits |
| **View** | B | Battery level |
| **Menu** | Esc | Exit and release torque |

The high jump (K) stays on the keyboard. The Q8 legs keep their own layout:
A switches gait, B shows the battery, X jumps, Y greets, LB resets the gait and
Menu exits.

The buttons are looked up by name in SDL's game controller mapping, since
their numbers differ between platforms: on macOS RB is button 10 and button 7
is a click of the left stick, while Windows' XInput numbers RB 5 and Menu 7.
Other pads SDL knows (other Xbox models, PlayStation) get the same layout. The
controller keeps driving the robot while another window has the focus; the
keys need the GUI window.

### Learned gaits (biomimetic legs)

While the robot stands, **G** steps through eight gaits, and only while it is
not walking: the slow and fast trots, then six gaits learned in simulation
(reinforcement learning, MuJoCo model of this robot), quietest first.
Hold **W** to walk, and release it to ease back to standing. Whichever gait is
selected, **S** walks backward with the backward trot (see
[Walking backward](#walking-backward-biomimetic-legs)), **A**/**D** turn on the
spot and **Q**/**E** curve (see
[Turning and curves](#turning-and-curves-biomimetic-legs)).

| Gait | Speed in simulation | |
|---|---|---|
| learned quiet trot, 0.10 / 0.15 / 0.20 m/s | 105 / 162 / 216 mm/s | softest landings, all margins of the trots kept |
| learned trot, 0.30 / 0.40 / 0.60 m/s | 309 / 410 / 598 mm/s | front and hind legs come within 11 to 13 mm (the trots keep 18) |

- **Forward.** The tables walk straight ahead. **S**, **A**, **D**, **Q** and
  **E** play gaits of their own instead; from walking forward the robot eases
  to standing and then into the new direction.
- **No feedback.** They play open loop and need no IMU or servo readings.
  Their heading can drift.
- **How frames are sent.** Each gait is one cycle of joint frames at 200 Hz,
  sent with move time 0 (no servo profile) as in training. A thread of their
  own sends them (`stream_trot` in `ratbot/operate.py`), so redrawing the
  window does not hold them back. Frames are picked by the clock, so a late or
  lost frame (ESP-NOW) is skipped instead of slowing the gait. The controller dongle forwards at most 250
  commands a second. If walking stutters or lags, set `TABLE_SEND_MS` in
  `ratbot/squro_gait.py` to 10 or 20 (100 or 50 Hz). Training held each
  target for 20 ms, so 50 Hz is still what the policy saw.
- **Starting.** A table is one cycle of a gait already at speed. Played at
  full swing from standing, its feet sweep back at up to 0.6 m/s under a body
  at rest, and the robot lurches for its first second. So every learned gait
  eases to the cycle's mean pose, then grows from no swing to the full table
  over `TABLE_RAMP_S` (0.8 s), in the cycle's own phase. On the full MuJoCo
  model the 0.30 to 0.60 m/s gaits' first half second turned the body at up to
  460 deg/s without this, against 60 to 80 deg/s while walking; with it they
  start no rougher than they walk. The turning tables (A, D, Q, E) start at
  full swing, as their search scored them.
- **Check the fast gaits first.** When you select a 0.30 m/s or faster gait,
  the GUI warns that the front and hind legs come closer than the trots allow.
  The training model has no collision geometry on the pushrods and cranks, so
  play such a gait with the robot hanging first and watch the legs. Step the
  speed up one gait at a time: the 5 V rails' real limit is not measured yet,
  and a servo below 3.5 V drops torque (**X** recovers it).

The tables are in `ratbot/gaits/`. They were exported by
`robot/rl/tools/ratbot_gait.py`, which also checks them on the full MuJoCo
model. To add one, copy its JSON there and add a line to `LEARNED` in
`ratbot/squro_gait.py`. On loading, every frame, and the ease from standing
into the gait, must keep each leg on its own kinematic branch, clear of the
change points and with elbows and knees clear of the floor. A gait that fails
is left out, and the log says why.

### Walking backward (biomimetic legs)

**S** walks backward with one trot, whichever gait **G** selected: 34 mm
stride lifted 20 mm, a 0.36 s cycle, at the standing height and stride
centres, so starting it does not slide the feet. Backing up needs a quick,
springy trot on this robot. The slow trot hardly backs up, and the learned
gaits only walk forward (played backwards, their tables drift sideways or
fall). Changing to or from forward passes through the standing pose. If the
turning tables are missing or fail their checks, this trot also turns on
**A**/**D** (10 to 25 deg/s), and **Q**/**E** walk straight ahead.

On the full MuJoCo model, over servo stiffness ×1, ×1.5 and ×2 and foot
friction 0.4 to 1.2 (worst / median / best):

| | backward (mm/s) | turning (deg/s) |
|---|---|---|
| backward and turning trot | 105 / 125 / 141 | 10 / 28 / 43 |
| fast trot (played S, A, D before) | 35 / 100 / 107 | 8 / 25 / 33 |
| slow trot (played S, A, D before) | −1 / 5 / 10 | 0 / 1 / 2 |

The trot was picked from 185 safe trots simulated this way, by its worst
case. Turning is slowest on a grippy floor. `ratbot/gait_sim.py` plays the
GUI's gaits on the model exactly as they are sent to the robot; run it to
check a gait change before trying it on the robot (it needs `mujoco`):

```bash
venv/bin/python ratbot/gait_sim.py                     # every gait, every direction
venv/bin/python ratbot/gait_sim.py --kp 2 --friction 0.4
```

### Turning and curves (biomimetic legs)

Whichever gait **G** selected, **A**/**D** turn on the spot and **Q**/**E**
curve left / right (the joystick's diagonals curve too). Each is one cycle of
joint frames, sent like the learned gaits (200 Hz, move time 0). Changing
between them, or to **W** or **S**, passes through the standing pose (about
1 s).

The legs only move fore and aft, so turning always slides stance feet sideways,
and on this long robot the servos must push the feet hard to do it. How hard
they push is set by the servo stiffness (Position P Gain 400, written by the
firmware), and turning depends on it more than on anything else. The old
turn (the backward trot) managed 10 to 25 deg/s at the measured stiffness and
3 to 16 deg/s with servos 20 % softer, which is why the robot hardly turned.
The new tables were found by a cross-entropy search over open-loop gaits on
the full MuJoCo model (`gait_sim.py`): stride and phase of each leg, cycle,
stance share, lift, height and reach. Each candidate was scored by its slowest
turn over servo stiffness ×0.8 to ×1.5 and foot friction 0.6 to 1.2.
Candidates had to keep every frame within what the servos can follow (no joint
commanded faster than 1900 deg/s; the XL330 runs 2300 unloaded), the rail
estimate at ×1 under 1.3 A, and the GUI's own leg limits, floor clearance
included.

- **Spin.** A diagonal pivot: the front left leg steps back 50 mm while the
  hind right steps forward 53 mm, and the other two barely step (2 to 5 mm),
  lifted 20 mm: 33 frames (165 ms) a cycle.
- **Curve.** A quick trot whose inner hind leg steps back (44 mm) while the
  other three step forward (27 to 56 mm), so the hind end swings out:
  30 frames (150 ms) a cycle.

On the full model, over foot friction 0.4 to 1.2, both directions (they are
mirror images); one run fell, the spin right at ×2 and friction 1.2:

| | stiffness ×0.8 | ×1 (measured) | ×1.5 | ×2 |
|---|---|---|---|---|
| **A**/**D** spin | 24–34 deg/s | 44–52 deg/s | 78–171 deg/s | 90–155 deg/s |
| old turn (backward trot) | 3–16 deg/s | 10–25 deg/s | | |
| **Q**/**E** curve, turn rate | 37–45 deg/s | 61–73 deg/s | 84–114 deg/s | 64–134 deg/s |
| **Q**/**E** curve, speed along the path | 97–118 mm/s | 170–199 mm/s | 274–339 mm/s | 276–397 mm/s |

At the measured stiffness the curve's radius is about 16 cm. The spin turns
about a point 1 to 4 cm from the body's centre at ×0.8 to ×1.5.

The spin replaced a faster one (80 ms a cycle, 61 to 86 deg/s at ×1 in the
model) that turned the robot into jerky twitching. That one asked the joints
for up to 4000 deg/s, which no XL330 can do, drew about 1.7 A per rail, and
turned only through how the model's servos lag behind; with a 40 ms gap in the
frames it fell to 8 to 15 deg/s. The new one, with a 40 ms gap after every
redraw, still turns at 23 to 41 deg/s.
`gait_sim.py` now reports a curve's speed along its path, in the body's own
heading; before, it measured from the starting heading, which on a strong curve
shows forward speed as sideways drift.

- **Check it hanging first.** The tables bring front and hind legs within
  13 mm (the trots keep 18); the GUI says so in the log at startup. The
  model has no collision geometry on the pushrods and cranks.
- **Rails.** At ×1 the spin draws up to 1.2 A and the curve up to 1.5 A on a
  5 V rail (99th percentile of the full model's estimate), against the 1.2 A
  estimated for four servos, which has not been measured. If servos
  drop torque (Input Voltage Error), press **X**.
- **Stiffer servos turn faster.** At P800 (×2) the same spin turns at 90 to
  155 deg/s in the model, at up to 3 A per rail. Turning plays at P400; the
  firmware's command 12 (below) could set P800, but check the rails first.
- **Open loop.** No IMU: the turn rate depends on the floor, and the heading
  drifts.

The tables are `ratbot/gaits/ratbot_turn_left.json` and `ratbot_turn_right.json`
(spin at vx 0.0, curve at `CURVE_VX`; `TURN_FILE` in `ratbot/squro_gait.py`).
Each also records the search's genome. They load only if every frame passes
the learned gaits' checks. The search and export are `robot/rl/tools/turn_search.py`
and `turn_export.py` (README of `robot/rl`).

### Getting up after a fall (biomimetic legs)

Press **F** when the robot lies on its back or on either side. It works after
**T** (standing or lying down), with the torque released, after a failed stand
up, and while walking (the trot stops first). The robot has no IMU and cannot
tell how it lies, so one motion is played from wherever it is:

1. The GUI reads the legs, sets full output and arms them where they are, as
   **T** does, then eases them to the first pose (every crank towards the low
   end of its travel) and holds it for 1.5 s. On its side, the robot rolls onto
   its back; on its back, it stays there.
2. A table (`ratbot/gaits/ratbot_recovery.json`, 200 Hz, move time 0, like the
   learned gaits) rolls it over a side onto its feet, ending in the CAD stance.
3. It rises to the standing pose as after **T**. About 8 s in all.

**Esc** stops it and releases torque. The GUI cannot see whether the robot got
up: if it still lies there, press **F** again. Keep hands clear: the legs swing
through their whole travel.

On the full MuJoCo model it stood up every time: from its back and both sides,
rolled ±0.3 rad and pitched ±0.2 rad off them, at servo stiffness ×0.9 to ×2,
foot friction 0.5 and 1.0, 2 and 15 ms of command latency, with and without
noslip (360 runs). It also stood in 384 runs with small random changes at
stiffness ×1 and ×1.5, in 108 runs of the GUI's own sequence on
`ratbot/gait_sim.py`, and from every angle it can lie at. `test_recovery.py`
replays nine of them. Simulation only, so far:

- Rolling off the back is marginal on these legs, because no joint swings
  sideways. An earlier motion stood in only 66 to 75 % of the small changes at
  the measured stiffness (×1), so expect the real robot to fail sometimes.
- Pressing **F** on a robot that is on its feet can tip it over (at ×1.5,
  within 22° of upright). Press **T** to stand up from its feet.
- The estimated current of the hind servos' 5 V rail stays under 1 A for 99 %
  of the motion at ×1 and goes over 1.2 A for 8 ms at most; with stiffer
  servos (×1.5) it goes over 1.2 A for up to 65 ms. If the hind servos drop
  torque (Input Voltage Error), press **X**.
- Tested on floors with friction 0.5 to 1.0, not on carpet or slopes.

Every frame keeps the trots' leg limits (each leg on its own branch, 25° from a
change point, knees and elbows folded no tighter than 40°, front and hind legs
18 mm apart). A table that breaks one does not load, and **F** is then
disabled with a warning in the log. The motion was found by a search on the
full model (`robot/rl/tools/recovery_table.py`). The learned stand-up policy
in `robot/rl` is not used: it needs an IMU, and its motion crosses the legs.

### Jumping (biomimetic legs)

Press **J** or **K** while standing (after **T**, not while walking). Both are
level jumps, chosen for the body's and the feet's height and the time in the
air, less the body's tilt. They differ in the servo gain they were made for:

- **J** (`ratbot/gaits/ratbot_jump_level.json`) plays at Position P gain 400,
  the gain every other motion uses. It works with the current firmware.
- **K** (`ratbot/gaits/ratbot_jump_level_p800.json`) plays at P gain 800, the
  gain the firmware's own Q8 jump uses, and jumps about twice as high. It needs
  the robot firmware from this branch (special command 12, below).

Each plays like the get-up: the legs ease from standing to the table's first
pose (the CAD stance), the 2 s table plays (200 Hz, move time 0), and the robot
rises to the standing pose again. For **K** the GUI first sets P gain 800 and
moves nothing until every leg servo has confirmed it. After the last frame it
sets 400 and waits for the confirmation again before the rise. A failure also
sets 400, and the firmware goes back to 400 by itself whenever torque goes off
(**Esc**, a lost link) and on **X**. A robot that does not answer the gain
command (older firmware) does not jump; the log says to flash the firmware.

Simulation results, not yet tried on the robot:

| | J (P 400) | K (P 800) |
|---|---|---|
| Landed, 144 full-model conditions | 95.8 % | 100 % |
| Body rise above takeoff, mean | 21 mm | 37 mm |
| Feet off the floor, mean | 52 mm | 60 mm |
| Time in the air, mean | 121 ms | 154 ms |
| Body tilt, mean / largest | 4.8° / 7° | 7.4° / 11° |
| GUI sequence on `gait_sim.py`, stiffness ×1 / ×0.8: air time | 125 / 117 ms | 220 / 207 ms |

The 144 conditions vary servo stiffness (×0.8 to ×1.5), stall torque (×0.75 to
×1), foot friction (0.4 to 1.2), command latency (5 or 15 ms) and body mass
(×1 or ×1.15). Every miss of **J** is at stiffness ×0.8: the softer front legs
give on landing and a lower front leg touches the floor.

Before the first jumps:

- **Power.** Each jump draws up to 6 to 7 A per 5 V servo rail in the current
  model, above 1.2 A for 70 ms (**J**) or 144 ms (**K**). The rails' real limit
  has not been measured. A rail that sags below 3.5 V makes the servos drop
  torque mid-jump (Input Voltage Error; **X** recovers it).
- Hang the robot and play the jump in the air first. Then try **J** before **K**
  on a hard floor, and catch the robot by hand the first few times.
- Keep hands clear: the legs push hard and fast.

**Firmware.** `firmware/ratbot_robot` takes special command 12: the first field
is the P gain for the leg servos (IDs 11-18), clamped to 400 to 800. The robot
answers with tag 61004, the gain it now holds, and a bit mask of the servos that
confirmed it. Every later profile change writes that gain too. It builds with
the espressif32 6.x platform (Arduino core 2); the newest platform (Arduino core
3) fails on the ESP-NOW receive callback, in code the gain command does not touch.

Both tables keep the trots' leg limits like the get-up; one that breaks a limit
does not load, and its key is then disabled with a warning in the log. They were
made on the full MuJoCo model in `robot/rl` (`Rat-Jump-Ref-Flat`,
`tools/jump_search.py`, `tools/jump_table.py`): **J** is a searched open-loop
table, **K** a policy trained on top of one. `test_jump.py` checks the gain
handshake, both keys and both jumps on `gait_sim.py`.

### 3D control: walking on the stick with the IMU (biomimetic legs)

Press **I** (Xbox: right bumper) while standing. The robot eases from the
standing pose into its gait in 0.5 s and then walks and steers from the left
stick: push forward to walk (up to 0.6 m/s), back to walk backward (up to
0.25 m/s), sideways to turn (up to 1 rad/s, a pivot with the stick centred
vertically, an arc otherwise). Centre the stick once after the ease; until
then the legs stand still. **I** again switches 3D control off: the robot
slows to a stop and the GUI eases the legs back to the standing pose.

**3D control stays on** until **I** again, whatever stops the robot. The
GUI then does what it takes to walk again, and the log says what that is:

| The robot stopped, or would not start, because | The GUI |
|---|---|
| It restarted (a brownout), or torque went off | Releases the legs and stands the robot up as **T** does, then walks on |
| It tipped over | Releases torque at once, so the legs go limp instead of fighting the fall; nothing gets it up by itself. Once **T** (or **F**) has stood it up again, it walks on |
| The IMU went quiet or is not found yet, the stick stopped arriving, a leg probe runs, no answer | Tries again every second while the robot stands |

While it waits the sticks start nothing else (no trot, no tilt from
standing), the knob says what it waits for, and **I** switches it off.
Keep clear of the legs: a restart can be followed by a stand-up without a
key press. A fall outside switched-on 3D control (while tilting from
standing) releases torque too. The triggers turn the head in 3D control
as well; the robot sends each head command between two leg frames as one
servo write. While held, W/S and A/D push
the stick halfway (about 0.22 m/s and 0.37 rad/s). Pressing **I** while not
standing reads the IMU once and logs its gravity and gyro readings without
moving anything.

The **steering knob** in the bottom right corner of the 3D view does the stick's
job with the mouse, the full range included: drag its handle up to walk, down
to walk backward, sideways to turn. It springs back to the centre when you let
go of the mouse (or the window loses focus), so the robot slows to treading in
place just as when you let go of the stick. While the mouse holds the knob it
overrides the Xbox stick and W/A/S/D; otherwise its handle shows the stick the
robot is getting, whichever input drives it, and the line under it the speed
and turn rate the robot reports. The small square in its centre is the robot's
deadzone. **I** still starts and stops 3D control.

The walking policy runs on the robot, not the laptop: every 20 ms the robot's
last four BNO085 gyro and gravity readings (80 ms) and the latest stick go
through a 36-64-64-8 network
in fixed point (the ESP32-C3 has no FPU; the status replies carry the time it
takes, not yet measured on the robot), and every 5 ms
the eight leg goals go out at P gain 400 with the servos' profile off. The
laptop only sends the raw stick at 50 Hz (special command 13); the robot
applies the deadzone, the curve and the slew limits itself. It stops by itself:

| Event | What the robot does |
|---|---|
| **I**, or no stick for 1 s | Slows to a stop, then hands the legs back |
| Stick older than 150 ms | Treats it as centred; it counts again once centred |
| IMU silent for 50 ms | Slows to a stop |
| Tilted past 60° | Stops at once; the GUI then releases torque, and **T** or **F** stands it up again |
| Torque off (**Esc**, a lost link) | Stops at once |

**Stand mode.** With the stick centred and the command down to zero for
0.26 s, the policy's correction fades out over 0.2 s and the gait clock stops,
so the legs hold a fixed pose; any stick brings both back within 0.2 s. The
first deployment shivered while standing: the policy kept playing a 2.5°
correction at the 3.5 Hz gait clock whatever the IMU read. In simulation stand
mode takes the standing body motion from 0.17 to 0.001 rad/s and costs nothing
measurable in starting, speed or pivots. The status replies carry the stand
level (field 19: 0 parked, 10 walking).

**Heading hold.** Walking with the stick's turn axis centred, the robot keeps
its heading: it turns by 2 rad/s per radian of heading error (at most
0.5 rad/s) towards the heading (from the BNO085's game rotation vector) it had when
the walk started or the last turn ended. The policy only sees the turn rate,
so without this the robot drifts off its line. In simulation (128 robots,
the 3.2 s after a turn) the heading drifted 10.7° on flat ground and 17.8° up
a 10° slope; with the hold 0.9° and 3.8°, and turns end where you leave them.
Up the slope 25 instead of 18 of 128 robots fell: held robots keep to the
steeper line, and the policy was not trained with the hold (a softer hold,
gain 1 and at most 0.25 rad/s, kept 5.7° with 23 falls). It is off while
standing (stand mode still parks), while you
turn, and until the turn command has died down after a turn, so the robot
keeps the heading it ends a turn with. The steering knob's line then reads
`hold` and the heading error (+ left); the status replies carry both
(fields 46 and 47, 0.01°). `GAIN` and `MAX` are in
`firmware/ratbot_robot/include/headingHold.h` (`GAIN` 0 turns it off). The
game rotation vector has no magnetometer, so its yaw drifts slowly; the hold
only uses it for the seconds of one straight stretch.

It refuses to start, and the log says why, when torque is off, a leg probe is
running, no BNO085 answers, the IMU is silent, the robot is tilted more than
32°, or the legs have no commanded pose.

The deployed policy is the second one (`robot/rl`, `Rat-Joystick-IMU-v2`, run
`2026-12-11_12-43-25_joystick_imu_v2_br1p0_gpu1`, update 4500). It was
trained for servos up to 2.2 times as stiff as the model's, up to 15 ms of
command delay, a level body and a roll/pitch rate cost. It trades speed and
turning for fewer falls. Simulation results on the silicone model, in a test
that draws the servos' P gain at 0.8 to 2.2 times the model's and 0 to 15 ms
of delay (32 trials per scenario), next to the first policy (update 3750 of
`Rat-Joystick-IMU`) in the same test. Not yet tried on the robot:

| | Deployed (v2, 4500) | First (v1, 3750) |
|---|---|---|
| Falls, flat and slopes up to 10° | 14 of 672 | 81 of 672 |
| Falls, servos twice as stiff | 4 of 128 | 51 of 128 |
| Speed over asked at 0.3 m/s (servos twice as stiff) | 1.12 (1.35) | 1.27 (1.51) |
| Top speed (0.6 m/s asked) | 0.48 m/s | 0.58 m/s |
| Speed ratio slow (0.1 m/s), reverse | 1.14, 0.81 | 1.05, 0.92 |
| Yaw achieved over asked: arcs, pivots | 0.64, 0.52 | 1.14, 1.15 |
| Turn response, p95 | 0.68 s | 0.42 s |
| Body roll/pitch rate while walking, RMS | 1.17 rad/s | 1.51 rad/s |
| Uphill, 4° / 9°: speed ratio | 1.10 / 1.03 | 1.23 / 1.16 |
| Slopes of 15° and more | mostly falls | mostly falls |

It turns right more weakly than left: at full stick an arc to the right
reaches 0.30 of the asked turn rate (left 1.01), a pivot 0.58 (left 0.85).
The first policy runs on the same firmware: to go back to it, restore
`include/joystickPolicy.h` from commit 3927d38 and flash.

**Hardware.** An Adafruit BNO085 breakout (4754) on the frame under the IMU
cover, on the I2C bus the fuel gauge uses (STEMMA QT / Qwiic cable), at
address 0x4A (0x4B also works). The firmware turns its axes into the robot's
(chip x = robot left, chip y = robot back). Check that before the first walk:
press **I** with the robot lying flat, then with the nose tipped down. Flat,
gravity reads about (0, 0, −1); nose down, its first value goes positive; left
side down, its second value goes positive. Spinning the robot left on the spot
gives a positive third gyro value. If a sign is wrong, fix `toBody` in
`firmware/ratbot_robot/src/control3d.cpp` before walking.

### Tilting the body (right stick)

Standing, push the Xbox right stick and the body tilts toward it: right lowers
the right side, forward lowers the nose. First the robot sets its feet: two
quick diagonal steps (front left with hind right, then front right with hind
left) into a shorter, slightly lower stance, where the legs have the most room
to tilt. Then the body leans, setting off gently and settling without
overshoot, like a critically damped spring (95 % there in 0.6 s). Let go and
it levels the same way, holds the stance for a second, and steps back to the
standing pose. It works from the standing pose (**A** / **T**) and in 3D
control whenever the left stick is centred and the robot stands still. The
left stick (or any button) levels the body first and then does its job; in 3D
control walking starts up to about 1.2 s later than usual, once the legs are
back in the gait's pose.

It runs on the robot (`firmware/ratbot_robot/include/bodyTilt.h`), like 3D
control: the laptop sends the raw right stick in the 3D control packet
(special command 13, fields 5 and 6; mode 3 tilts from standing). The tilt
stance puts the front feet 10 mm further back and the hind feet 4 mm further
forward than the standing pose, with the body 5 mm lower. The feet step there
(8 mm lift, 0.2 s a step), because they cannot slide there: friction holds
them and the servos only strain. In the stance each foot moves straight up or
down in its leg's plane by its lever arm times the sine of the angle. The legs
have no sideways joint, so a roll also shifts the body sideways over the feet.
The reachable tilt is a diamond, so a diagonal reaches less than a straight
push:

| Direction | Tilt at full stick |
|---|---|
| Right / left | 26° |
| Nose down | 13.75° |
| Nose up | 12.75° |
| Diagonals | about 9° roll and 9° pitch |

Every pose the tilt can send, a degree past each edge and every moment of the
steps included, keeps the trots' margins (leg gap, change points, fold, knee
clearance) and the joints' travel. That holds stepping from the standing pose
and from each of 3D control's parked poses. Each foot reaches its new place at
the top of its lift and then sets straight down: a hind foot that lifted
before moving would bring its knee too close to the front leg when 3D control
parks the feet close together. `test_body_tilt.py` checks the margins, and
`firmware/ratbot_robot/test_host/test_tilt.cpp` checks the rest on the host:

```bash
cd firmware/ratbot_robot
c++ -std=c++17 -O2 -I include test_host/test_tilt.cpp -o /tmp/q8-tilt && /tmp/q8-tilt
```

A slow IMU trim (up to 3°) pulls the measured tilt to the asked one. It
counts from the IMU's reading before the feet move, so a sloped floor or a
crooked IMU does not count as tilt, but a stance the steps left a little
crooked does.

On the MuJoCo silicone model (the firmware's own tilt code in closed loop with
the simulated IMU, at the model's servo stiffness, 0.8 times and twice it) the
robot stood in every case. Full stick measured 25 to 27° of roll, 12.5 to
13.5° nose down and 13.5 to 14° nose up, and the diagonals about 9 to 10.5°
roll with 8 to 10.5° pitch. The model's servos are soft: there, the steps mostly dip
the body instead of lifting the feet, and the feet reach only part of the
stance (the first front foot 3 to 8 mm of its 10 mm, more with stiffer
servos). The tilt still comes out as asked, and the servos stay under a third
of their torque limit, as standing costs a fifth. At full roll the feet slide
up to about 13 mm; everywhere else under 7 mm. Back in the standing pose
the feet sit up to 4 mm from where they started. **Watch the first tilts on the robot**: whether the feet
really lift in the steps, and how far the stance creeps.

The status replies carry the tilt the legs make (fields 20 and 21), the IMU's
tilt since before the steps (22, 23) and the trim (24, 25), in 0.01° (roll
right side down, pitch nose down), offset by 32768. While it tilts from
standing, the line under the 3D view shows the tilt. The robot refuses to
start a tilt from standing for the same reasons as 3D control, and when the
legs are not in the standing pose. It stops by itself the same way too, but
always levels and steps back to the standing pose first, except when it
tips past 60°. **Check the IMU signs (above) before tilting**: with a wrong
sign the trim pushes the wrong way, by up to 3° or until the tilt reaches
its limit.

The limits, the spring (OMEGA) and its top speed, the trim, the steps and the
tilt stance are constants at the top of `bodyTilt.h`. After changing them, run
`test_body_tilt.py`.

**Firmware.** Flash `firmware/ratbot_robot` (both the robot and the dongle
firmware build with the espressif32 6.x platform, pinned in `platformio.ini`;
the dongle needs no change). A robot with older firmware does not answer; the
log then says to flash it. The BNO085 stretches the I2C clock, which ESP32
chips are known to handle badly; if the IMU check fails or the robot reports
the IMU silent, the BNO085's UART-SHTP or SPI mode is the fallback.

When the BNO085 goes quiet, the robot enables its reports again after 200 ms,
and resets it if they are still missing 300 ms later (then once a second).
After 4 s without a report it closes the BNO085 and looks for it again. A
BNO085 the robot did not find (at boot, or after closing it) it looks for
every second. Before each search it checks the I2C bus: a BNO085 that kept
running through a brownout of the ESP32 (no reset line reaches it) can hold
SDA low, and the robot then clocks SCL until it lets go. Firmware before
this looked only once, at boot, so after a brownout 3D control refused to
start (no BNO085 IMU answers) until the robot was switched off and on.
The status replies carry why the robot last started (field 26,
`esp_reset_reason_t`: 9 is a brownout) and how long ago (27, s), and the IMU's
record since: gaps past 50 ms and the longest gap in ms (28, 29), the
watchdog's kicks (30 reports enabled again, 31 resets) and every BNO085 reset
(32), the searches that found none (44) and the times it was closed and
looked for again (45). The IMU check (I while lying down) prints them, and
the log warns when the robot has restarted since its last reply. This works with the battery on,
when the robot's USB port does not.

The network and its tables live in `firmware/ratbot_robot/include/joystickPolicy.h`,
generated from the exported policy:

```bash
cd firmware/ratbot_robot
python tools/joystick_header.py policy/joystick_policy.npz   # writes the header and test_host/joystickGolden.h
c++ -std=c++17 -O2 -I include -I test_host test_host/test_joystick.cpp -o /tmp/q8-joystick && /tmp/q8-joystick
```

The host test replays 300 steps of the simulator's controller through the
firmware's code and checks every joint target to 2e-4 rad. `test_imu_walk.py`
checks the GUI side: the packets, the replies and the start and stop paths.

### 3D model view (biomimetic legs)

With biomimetic legs fitted, the picture is the robot's MuJoCo model, the one
the simulation and the reinforcement learning use, built from the Fusion
document `Q8bot_rev2_5_SQuRo_Leg_silicone`: silicone socks on the feet, the
silicone tail, the BNO085 IMU (`ratbot/model/`; `gait_sim.py` still runs on
the resin-feet model the gait tables were made on, `ratbot/model_resin/`). It
shows the pose last sent to the robot: standing up, walking, turning, lying
down and the head. Each command reaches its target over its move time, as the
servos do. While the legs are released it shows the angles read back from the
servos, once there is a reading. Drag the picture to turn the view, scroll to
zoom, double-click to reset.

The body rests on its lowest front and hind feet, measured on the model's own
contact geometry (the socks reach 2 to 4 mm below the gaits' foot model, so
standing it sits that much higher and 0.7° nose up). Nothing is simulated, but
the robot walks over the floor as its gaits move it, leaving its path behind
as a blue line; the camera and the floor go along. A trot, and any other leg
motion, moves the body by its feet: a foot on the floor does not slip, so as
the legs push it back the body goes forward, and it turns as they push
unevenly (the turn with the least sideways sliding). The learned and turning
gaits are springy, on one foot or none for part of a cycle, so their joint
angles alone do not tell where the body goes: while one plays, the body moves
at the speed and turn rate it had on the full model (recorded in its table),
growing through the gait's ramp. On the model the trots then go about as fast
as their stride says (fast trot 155 mm/s, 145 by stride and stance time); on
the robot, as on the full model, they slip and go slower.

In 3D control (**I**) and while the right stick tilts the body, the robot
drives the legs itself, so the view follows its status replies instead,
which come every 20 ms while it runs: the leg goals it last wrote, the
gravity its IMU reads and its heading. The body leans as the IMU reads and
rests on its lowest foot, turns with the robot and walks off across the floor
from wherever the GUI's gaits left it.
The bottom left of the view says how far it has gone, forward and left of
where it started, and its heading. The robot measures no speed, so the
distance is its filtered speed command integrated along the IMU heading: the
path shows where the robot was steered and drifts from where it went as far as
it slips or falls short. Once 3D control stops, the legs follow the GUI's
commands again and the body walks on with its steps from where the robot got
to. Double-click brings it back to the middle of the floor. Firmware from before
these replies (`firmware/ratbot_robot`, flash it again) sends no legs or
heading: the view then keeps the standing legs and turns at the commanded
rate, and the log says so when 3D control starts.

The view needs `mujoco` (in `requirements.txt`). Without it, or without
OpenGL, the GUI shows the schematic picture as before and the log says why.
It renders on its own thread at 30 frames a second; on an M1 Pro the GUI loop
kept 159 of its 160 iterations a second. `ratbot/model/README.md` says how to
update the model after a new Fusion export.

Press **L** to change the leg design. The picker lists Q8, Full range and
Biomimetic; Up/Down choose, Enter starts the attachment calibration for that
design, Esc cancels without changing anything. Calibration drives every joint
to the design's mounting pose and holds it there while the linkages are fitted.
Support the robot first: the feet leave the ground and torque is held until you
press Enter or Esc. See [Leg designs and attachment calibration](docs/leg_designs.md)
for the geometry, the mounting poses and the head-servo wiring.

Press **O** (biomimetic legs) for the **symmetry calibration**, for a robot that
stands and walks crooked because its legs are a little bent. Lift the robot so
the legs hang free and press Enter: the legs are released, driven to the
standing pose at low output, and every joint is swept from there to its stops,
with its partner held at the standing angle on both sides. For each front and
hind joint pair, the more restrictive stop (the one nearer the standing pose)
lines the pair up: the side that stops sooner keeps its zero, the other side's
moves by the difference. Both sides then get one range, the tighter stop each
way less 2°. The legs are released and the log shows the result per pair;
Enter stores it on the robot, Esc discards it. Backspace, before starting,
clears the stored calibration.

The robot keeps the calibration across restarts and reflashing
(`firmware/ratbot_robot/include/jointTrim.h`, special command 15). It adds the
offsets to every leg goal and takes them off every position it reports, so the
GUI, the tables and 3D control all work in the same model angles. Only gait
motion is clamped to the range: the GUI's trots and learned gaits, and 3D
control and body tilt on the robot. Sitting, rearing, standing up and the
jumps are not, since the range was measured only around the standing pose.
Re-run it after refitting a leg; the assembly firmware neither uses nor
clears it.

Where the 3D view is not shown (Q8 legs, or no MuJoCo), the GUI shows
pictures: one for all eight gaits, sitting and rearing, **for each leg
design**. The picture follows **G**, **P** and **U**, and returns to the
selected gait after lowering; fitting a different design through **L** swaps
the whole set, along with that design's gait table and static poses. These are
illustrations of the commanded geometry, not live measurements. Regenerate
every design's pictures after changing gait or pose parameters:

```bash
venv/bin/python ratbot/pose_preview.py
```

They are written to `docs/poses/<design>/`.

Run the hardware-free geometry, input, image and GUI tests:

```bash
venv/bin/python -m unittest discover -s . -p 'test_*.py' -v
```

## Building a Single Executable from Source

Follow these steps to build a standalone executable that can run without Python installed:

### 1. Clone the Repository

```bash
git clone https://github.com/SamedVossberg/RatBot.git
cd RatBot/python-tools
```

### 2. Create a Virtual Environment (Recommended)

**Windows (Command Prompt):**
```cmd
python -m venv venv
venv\Scripts\activate
```

**Windows (PowerShell):**
```powershell
python -m venv venv
.\venv\Scripts\Activate.ps1
```

**macOS/Linux:**
```bash
python3 -m venv venv
source venv/bin/activate
```

### 3. Install Dependencies

First, install the runtime dependencies:
```bash
pip install -r requirements.txt --force-reinstall
```

Then, install PyInstaller for building the executable:
```bash
pip install pyinstaller
```

The `--force-reinstall` flag ensures all packages are properly installed even if they already exist.

### 4. Build the Executable

Run the appropriate build script for your operating system:

**Windows (Command Prompt):**
```cmd
build_exe.bat
```

**Windows (PowerShell):**
```powershell
.\build_exe.ps1
```

**macOS/Linux:**
```bash
./build_exe.sh
```

The build process will:
- Check that PyInstaller is installed
- Clean previous builds
- Package the application with all dependencies
- Embed instruction images into the executable
- Create a single-file executable

### 5. Find the Executable

The built executable will be located in:

```
dist/
├── ratbot.exe         (Windows)
└── ratbot             (macOS/Linux)
```

### Running the Executable

**Auto-detect COM port:**
```bash
./dist/ratbot
```

**Specify COM port:**
```bash
./dist/ratbot COM3              # Windows
./dist/ratbot /dev/ttyUSB0      # Linux
```

**Enable debug logging:**
```bash
./dist/ratbot --debug
```

**Combine options:**
```bash
./dist/ratbot COM3 --debug
```

## Distribution

The executable in `dist/` is fully self-contained and can be:
- Copied to other computers without Python installed
- Run directly from USB drives
- Distributed to end users

**Note:** The executable is platform-specific (Windows .exe will not run on macOS/Linux and vice versa).
