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
pick the fitted design and press R to record it. `--legs Q8` or
`--legs BIOMIMETIC` skips detection. Biomimetic legs start released: set the
robot on its feet and press **T** to stand up, **T** again to crouch. See
[Leg designs](docs/leg_designs.md) for how the sweeps are kept safe.

### Learned gaits (biomimetic legs)

While the robot stands, **G** steps through ten gaits, and only while it is
not walking: the slow and fast trots, then six gaits learned in simulation
(reinforcement learning, MuJoCo model of this robot), quietest first, then
the two speeds of the [learned steering](#learned-steering-curves-and-turning-biomimetic-legs).
Hold **W** to walk, and release it to ease back to standing. **S** walks
backward and **A**/**D** turn on the spot with the backward and turning trot
whichever gait is selected, except the learned steering (see
[Walking backward and turning](#walking-backward-and-turning-biomimetic-legs)).

| Gait | Speed in simulation | |
|---|---|---|
| learned quiet trot, 0.10 / 0.15 / 0.20 m/s | 105 / 162 / 216 mm/s | softest landings, all margins of the trots kept |
| learned trot, 0.30 / 0.40 / 0.60 m/s | 309 / 410 / 598 mm/s | front and hind legs come within 11 to 13 mm (the trots keep 18) |

- **Forward.** The tables walk straight ahead. **S**, **A** and **D** play the
  backward and turning trot instead; from walking forward the robot eases to
  standing and then into the new direction.
- **No feedback.** They play open loop and need no IMU or servo readings.
  Their heading can drift.
- **How frames are sent.** Each gait is one cycle of joint frames at 200 Hz,
  sent with move time 0 (no servo profile) as in training. Frames are picked
  by the clock, so a slow GUI loop or a lost ESP-NOW packet skips a frame
  instead of slowing the gait. The controller dongle forwards at most 250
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
  start no rougher than they walk.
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

### Walking backward and turning (biomimetic legs)

**S** walks backward and **A**/**D** turn on the spot with one trot, whichever
gait **G** selected: 34 mm stride lifted 20 mm, a 0.36 s cycle, at the
standing height and stride centres, so starting it does not slide the feet.
The legs only move fore and aft, so the robot cannot step sideways: **A** and
**D** turn it in place, which slides the stance feet sideways. Backing up and
turning both need a quick, springy trot on this robot. The slow trot does
neither, and the learned gaits only walk forward (played backwards, their
tables drift sideways or fall). Changing between backward and the two turns
while walking hands over where the feet meet; changing to or from forward
passes through the standing pose.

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

### Learned steering: curves and turning (biomimetic legs)

The last two gaits **G** reaches, "learned steering trot" at 0.10 and
0.20 m/s, come from one policy that was trained to steer. With one selected:

| Key | Plays |
|---|---|
| **W** | forward at the gait's speed |
| **Q** / **E** | a curve to the left / right at that speed, 0.5 rad/s commanded |
| **A** / **D** | turning on the spot, 0.5 rad/s commanded |
| **S** | the backward and turning trot |

Changing between them while walking passes through the standing pose (about
1 s). The tables do not hand over mid-stride: at the same point of the cycle
two of them differ by 10 to 20 deg. With every other gait **Q** and **E** walk
straight ahead, as before.

On the full MuJoCo model, through the GUI's own sequence (`gait_sim.py`), over
foot friction 0.4 to 1.2:

| | servo stiffness ×1 (measured) | ×1.5 | ×2 |
|---|---|---|---|
| forward, 0.10 / 0.20 m/s | 110–147 / 218–299 mm/s over all three, never fell | | |
| turning on the spot | 16–39 deg/s | 37–54 deg/s | 24–54 deg/s, fell 3 times in 8 |
| curve, 0.10 m/s | 18–95 mm/s, 16–41 deg/s | −14–60 mm/s, 38–57 deg/s | −28–41 mm/s, 40–71 deg/s |
| curve, 0.20 m/s | 81–176 mm/s, 17–32 deg/s | −55–36 mm/s, 46–69 deg/s | fell 7 times in 8 |

The backward and turning trot turns at 10 to 43 deg/s and never fell there.
So at the measured stiffness the learned steering turns and curves on every
floor tried. If the servos turn out stiffer, the curves turn on the spot more
than they move, and at twice the stiffness the faster curve and some spins
fall (**F** gets the robot up).
Commanding 1 rad/s turned twice as fast but fell in 14 of the 48 runs, all
with stiffer servos, so the GUI plays 0.5 rad/s.

- **Check it hanging first.** The curves, the spins and forward at 0.20 m/s
  bring front and hind legs within 12 to 17 mm (the trots keep 18), and the
  0.20 m/s curve folds a knee or elbow to 39 deg; the GUI warns when the gait
  is selected. Forward at 0.10 m/s keeps every margin of the trots.
- **Rails.** The full model's 5 V rail current stays under 0.6 A for 99 % of
  every table.
- **Open loop.** Like the other learned gaits, no IMU: the turn rate depends
  on the floor, and the heading drifts.

The tables are `ratbot/gaits/ratbot_steer_wz+0.0.json`, `wz+0.5` and `wz-0.5`
(forward, left, right), exported by `robot/rl/tools/ratbot_gait.py` from run
`2026-12-04_21-00-21_steer_diff_blind`, model_2999 (README of `robot/rl`,
Differential steering). `STEERING`, `STEER_CURVE` and `STEER_SPIN` in
`ratbot/squro_gait.py` pick the speeds and turn rates; each speed loads only
if all of its tables pass the same checks as the learned gaits.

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

### 3D model view (biomimetic legs)

With biomimetic legs fitted, the picture is the robot's MuJoCo model, the one
the simulation and the learned gaits use, built from the Fusion document
(`ratbot/model/`). It shows the pose last sent to the robot: standing up,
walking, turning, lying down and the head. Each command reaches its target
over its move time, as the servos do. While the legs are released it shows the
angles read back from the servos, once there is a reading. The body rests on
its lowest front and hind feet; nothing is simulated, so the robot walks on
the spot. Drag the picture to turn the view, scroll to zoom, double-click to
reset.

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
