# RatBot

**Looking for hardware files? The STL files for every printed part are in the [Releases](https://github.com/SamedVossberg/RatBot/releases) section of this repository.**

RatBot is a small quadruped robot shaped like a rat. It is built on [Q8bot](https://github.com/EricYufengWu/q8bot) by Yufeng (Eric) Wu. It uses the Q8bot main PCB, which the leg servos plug into directly without cables, eight DYNAMIXEL XL330-M077-T servos for the legs, an ESP-NOW link between two Seeed Studio XIAO ESP32C3 boards, and a Python control GUI on the laptop. Biomimetic double parallelogram limbs replace the Q8bot five bar legs, a head sits on a ninth servo, and a passive WIP tail is mounted at the back.

<p align="center">
  <img src="docs/public/RatBot_render_sitting.png" alt="CAD rendering of RatBot sitting upright" width="98%">
</p>

## Hardware

| | |
|---|---|
| Size | 335 mm from nose to tail tip (188 mm without the tail), 80 mm wide, 83 mm tall standing |
| Mass | 297 g as modelled, of which 46 g is printed PA12; 318 g with the IMU, its cover and silicone socks and tail (Fusion design `Q8bot_rev2_5_SQuRo_Leg_silicone`, the model the 3D control was trained on; the GUI's 3D view and `gait_sim.py` still use the earlier model, on which the get-up, jump and turn tables were made) |
| Servos | 9 × DYNAMIXEL XL330-M077-T: two per leg and one for the head |
| Legs | Double parallelogram limbs with six 692ZZ bearings each |
| Tail | Passive and printed in one piece, designed to clear the floor while standing and to touch down once the robot rears past about 20° |
| Electronics | Q8bot main PCB with a XIAO ESP32C3, two 14500 Li-ion cells |
| IMU | BNO085 (Adafruit 4754) on the I2C bus, for walking and steering on the stick with the on-robot IMU policy ([3D control](python-tools/README.md#3d-control-walking-on-the-stick-with-the-imu-biomimetic-legs)) |

<p align="center">
  <img src="docs/public/RatBot_render_side.png" alt="Side view of RatBot standing on all four legs" width="98%">
</p>

The [RatBot parts list](docs/instructions/ratbot_parts.md) gives the print quantities for all 18 STL files and the off-the-shelf parts, read from the Fusion design the STLs were exported from.

## Repository

| Folder | Contents |
|---|---|
| [`firmware/ratbot_robot`](firmware/ratbot_robot) | Robot firmware: receives joint targets over ESP-NOW and drives the leg servos |
| [`firmware/ratbot_controller`](firmware/ratbot_controller) | Firmware for the USB dongle that relays commands from the laptop |
| [`firmware/ratbot_motor_config`](firmware/ratbot_motor_config) | The [guided RatBot assembly](firmware/ratbot_motor_config/ASSEMBLE_SQURO.md) (servo setup, head and legs), and tools for [replacing a single servo](firmware/ratbot_motor_config/REPLACE_ID18.md) |
| [`firmware/ratbot_servo_diagnostics`](firmware/ratbot_servo_diagnostics) | Read-only servo bus diagnostics and bounded tests of a single servo |
| [`python-tools`](python-tools) | The control GUI: gaits on keyboard or joystick, sitting and rearing poses, a live 3D view of the robot's MuJoCo model |
| [`docs/instructions`](docs/instructions) | Sourcing, assembly and software setup guides from Q8bot, plus the [RatBot parts list](docs/instructions/ratbot_parts.md) |

## Getting Started

1. Print the parts from the latest release and get the hardware in the [parts list](docs/instructions/ratbot_parts.md).
2. Set up the servos and fit the head and the biomimetic legs with the guided assembly console, body batteries-down as in the STL files: see [RatBot assembly](firmware/ratbot_motor_config/ASSEMBLE_SQURO.md).
3. Flash `firmware/ratbot_robot` to the robot and `firmware/ratbot_controller` to the dongle with [PlatformIO](https://platformio.org/).
4. Start the GUI:

```bash
cd python-tools
python -m venv venv
source venv/bin/activate
pip install -r requirements.txt
cd ratbot
python operate.py
```

[Software Setup](docs/instructions/software_setup.md) covers pairing and troubleshooting. The [python-tools README](python-tools/README.md) describes the sitting (**P**) and rearing (**U**) poses, the learned gaits (**G**), turning on the spot (**A**/**D**) and curves (**Q**/**E**), getting up after a fall (**F**), the jumps (**J** at P gain 400, **K** at 800), fault recovery (**X**) and the tests that run without hardware.

<p align="center">
  <img src="python-tools/docs/gui/gui_model_walk.png" alt="RatBot control GUI" width="80%">
  <br>
  <em>The control GUI walking backward: the robot's MuJoCo model, built from the Fusion design, in the pose last sent to the robot.</em>
</p>

## Credits and License

RatBot is derived from [Q8bot](https://github.com/EricYufengWu/q8bot) by Yufeng (Eric) Wu. The firmware, python-tools and setup guides started from Q8bot at commit `f86fefc`. The first commit of this repository holds those files unchanged, so the history after it shows everything RatBot changed. If you build on this work, please also cite the Q8bot papers: [design, IROS 2025](https://ieeexplore.ieee.org/abstract/document/11246322) and [control and data acquisition, UR 2025](https://ieeexplore.ieee.org/abstract/document/11078123/).

Like Q8bot, this repository is released under the [MIT License](LICENSE).
