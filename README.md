<div align="center">

# sim2servo

**Run MuJoCo-trained policies on servo robots with the same loop in simulation and on hardware.**

A small C++17 runtime with Python bindings for robots built from Feetech STS and Dynamixel X-series
servos (SO-101, LeKiwi, Open Duck Mini, Koch). Every tick is logged for calibration, and calibrated
actuator values go straight back into the simulator.

[![CI](https://github.com/KarinaKKarinaK/sim2servo/actions/workflows/ci.yml/badge.svg)](https://github.com/KarinaKKarinaK/sim2servo/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)](https://en.cppreference.com/w/cpp/17)
[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776AB.svg)](https://www.python.org)

[Quick start](#quick-start) · [How it works](#how-it-works) · [Hardware](#supported-hardware) · [Status](#status) · [Build](#build-from-source) · [ROS 2](#ros-2) · [Roadmap](#roadmap) · [Design](docs/DESIGN.md)

</div>

<p align="center"><img src="https://raw.githubusercontent.com/KarinaKKarinaK/sim2servo/main/docs/beam_demo.gif" width="960" alt="Two SO-101 arms in MuJoCo balancing a ball on a beam held in the gripper"></p>
<p align="center">Two 5-gain beam controllers, one tuned on stock and one on ActuatorID-calibrated actuator values,
both run through the sim2servo loop on the calibrated model.</p>
<p align="center"><img src="https://raw.githubusercontent.com/KarinaKKarinaK/sim2servo/main/docs/beam_results.png" width="760" alt="Ball position against time for both policies, and RMS ball error from six starts"></p>
<p align="center">On the calibrated model the stock-tuned controller never settles within 2 cm (0/6, RMS 4.1 cm) and the
calibrated one always does (6/6, RMS 0.9 cm). On the stock model the result reverses. The actuator values change which
controller works; a gain on the real arm is not shown yet and is the v0.1 test. Made by <a href="docs/make_demo.py">docs/make_demo.py</a>.</p>

## Why

- **One loop, two backends.** The policy loop talks to a `Bus`. `MujocoBus` is the simulator,
  `FeetechBus` and `DynamixelBus` are the real servos. A policy is tested in sim with the exact code
  that runs on the robot.
- **Every run is calibration data.** `run` timestamps each read and write and logs them in the CSV
  format [ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl) fits.
- **Calibrated sim in one command.** `export` turns ActuatorID's fitted values into a calibrated
  MuJoCo model, including the servo firmware's acceleration limit.
- **A robot is one YAML file.** Servo IDs, offsets, limits, policy inputs and outputs, rate.

## Quick start

No robot needed: without `--port` every command runs against the robot's MuJoCo model. On hardware, `run` and `probe` move the arm from where it rests to its home pose over 3 s, back afterwards, and switch the motors off on exit.

`pip install sim2servo` installs the latest release from [PyPI](https://pypi.org/project/sim2servo/), with wheels
for Linux (x86_64, aarch64), macOS (arm64) and Windows (AMD64). To build from source instead you need a C++17
compiler and CMake 3.20 or newer, as below. The Windows wheel runs MuJoCo, ONNX policies and `export`; it has no Feetech or Dynamixel bus, so `--port` gives a clear error there:

```bash
git clone https://github.com/KarinaKKarinaK/sim2servo.git && cd sim2servo
python3 -m venv .venv && . .venv/bin/activate   # own environment: pins mujoco==4.1.0
pip install ".[train]"                          # builds the C++ core; [train] adds numpy and onnx
python examples/beam/train.py                   # retrains the beam policy, rewrites examples/beam/beam.onnx
sim2servo run --robot so101 --policy examples/beam/beam.onnx --duration 10
```

```python
from sim2servo import Robot

Robot("so101").run("examples/beam/beam.onnx", hz=50)                         # simulation
Robot("so101", port="/dev/ttyACM0").run("examples/beam/beam.onnx", hz=50)    # real arm
```

## How it works

```mermaid
flowchart LR
    A[Train in MuJoCo] --> B[sim2servo run<br/>real robot]
    B -->|run.csv, every tick| C[ActuatorID<br/>fit actuators]
    C -->|my_arm.toml| D[sim2servo export<br/>calibrated MuJoCo model]
    D --> A
```

| Command | What it does |
|---|---|
| `sim2servo run --robot so101 [--port P] --policy p.onnx` | Fixed-rate loop: read, run the ONNX policy, write. Logs `run.csv`. |
| `sim2servo run --robot so101 --port P --policy excite` | No policy file: small multisine around home on every joint (`excite: {amplitude: 0.05}` in the YAML, rad). Logs `run.csv` for ActuatorID without sensors. |
| `sim2servo calibrate --logs runs/ --out my_arm` | Fits the logs with ActuatorID (`pip install actuatorid`). |
| `sim2servo export --from my_arm.toml --to mujoco --model so101.xml --out so101_cal.xml` | Writes a calibrated copy of the MuJoCo model. |
| `sim2servo export --from library:sts3215-follower --model so101.xml` | The same with values from ActuatorID's library (`pip install actuatorid`), no arm needed. |
| `sim2servo run --robot so101 --model so101_cal.xml --policy p.onnx` | The same loop on the calibrated sim. |
| `sim2servo run --robot so101 --firmware my_arm.toml --policy p.onnx` | The sim with ActuatorID's firmware servo model (`actuatorid-calibrate --actuator firmware`): the STS3215's own 1 kHz position loop drives each joint. Needs a 1 ms timestep. |
| `sim2servo probe --robot so101 --port P` | Timing check: loop period, jitter, overruns, command-to-motion onset. |

With `--firmware`, the bundled so101 uses its 1 ms model, `robots/models/so101_beam_1ms.xml`, which includes
`so101_beam.xml` and sets `<option timestep="0.001"/>`. For your own robot, put a `<model>_1ms.xml` like it next to
the robot's sim model; a `--model` must already step at 1 ms.
Results go to stdout as aligned fields, notes to stderr; `-q`/`--quiet` keeps only the results.
A wrong file, port or flag prints `error:` and a `hint:` and exits with status 2. `sim2servo --version` prints the version.

### From ActuatorID values to a policy on the SO-101

The workflow for v0.1, with the wrist policy in [examples/so101_follower](examples/so101_follower/README.md),
which reads only the servos. Use `/dev/tty.usbmodem*` as the port on macOS.

```bash
# 1. Fit the actuators with ActuatorID (pip install actuatorid). Either let it record the arm:
actuatorid-calibrate --record /dev/ttyACM0 --out my_arm
#    or log runs with sim2servo (two or more; the last by name is held out) and fit those:
sim2servo run --robot so101 --port /dev/ttyACM0 --policy excite --duration 60 --log runs/excite_1.csv
sim2servo calibrate --logs runs --out my_arm

# 2. Calibrate the sim model, including the firmware's acceleration ramp:
sim2servo export --from my_arm.toml --to mujoco --model robots/models/so101_beam.xml --out so101_cal.xml

# 3. Run the policy in the calibrated sim:
sim2servo run --robot examples/so101_follower/so101_wrist.yaml --model so101_cal.xml \
    --policy examples/so101_follower/wrist_swing.onnx --duration 10 --log sim.csv

# 4. Run the same policy on the arm (set your offsets in so101_wrist.yaml first):
sim2servo run --robot examples/so101_follower/so101_wrist.yaml --port /dev/ttyACM0 \
    --policy examples/so101_follower/wrist_swing.onnx --duration 10 --log real.csv
```

`sim.csv` and `real.csv` have the same columns, so the swing of the two can be compared directly.
ActuatorID writes the acceleration limit (about 40 rad/s^2 on the SO-101) into `my_arm.toml`; `export`
stores it in the model and `MujocoBus` rate-limits each command with it, as the servo firmware does.
`calibrate --model` does the same for its calibrated copy. Steps 2 and 3 are covered by the tests;
step 4 has not been run on hardware yet.

Without an arm to fit, take measured values from ActuatorID's library (actuatorid 0.19.2 or newer for
the `-noramp` entries). Any `--from` or `export()` values argument takes a `library:` name:

| Entry | Use |
|---|---|
| `library:sts3215-follower`, `library:sts3215-leader` | Fitted with the firmware acceleration ramp, which `export` stores and `MujocoBus` applies. |
| `library:sts3215-follower-noramp`, `library:sts3215-leader-noramp` | Fitted without the ramp, for a plain MJCF. `export` writes no acceleration limit. |

```python
import sim2servo
sim2servo.export("library:sts3215-follower", "so101.xml", "so101_cal.xml")
joints = sim2servo.load_actuatorid("library:sts3215-follower-noramp")   # ActuatorValues per joint
```

`probe` onset is not the actuator delay. On the SO-101 motion starts 45 to 50 ms after a step, but
most of that is the firmware's acceleration ramp. ActuatorID fits delay and acceleration limit
separately, so use it, not `probe`, for calibration. Details in [docs/DESIGN.md](docs/DESIGN.md).

## Supported hardware

| Servos | Bus | Robots | Platforms | Run on hardware |
|---|---|---|---|---|
| Feetech STS3215 (STS/SMS protocol) | `FeetechBus` | SO-101, LeKiwi, Open Duck Mini | Linux, macOS | SO-101 follower and leader, macOS (2026-12-15) |
| Dynamixel X-series (XL330, XL430, XM430), Protocol 2.0 | `DynamixelBus` | Koch v1.1, WidowX, OpenManipulator | Linux, macOS | not yet |
| MuJoCo | `MujocoBus` | any robot with a model | Linux, macOS, Windows | n/a |

Choose the servos in the robot YAML with `bus: {type: feetech}` (default) or `bus: {type: dynamixel}`.
[robots/so101.yaml](robots/so101.yaml) is the reference config. [robots/koch_follower.yaml](robots/koch_follower.yaml)
uses LeRobot's servo IDs; its limits are placeholders.

## Status

v0.0. Everything works in simulation and CI (Ubuntu x86 and ARM, macOS): the loop, `MujocoBus`, ONNX
policies, `probe`, `export`, `calibrate` and the beam example. Both servo buses are tested against
fake servos at the packet level. `FeetechBus` has driven a real SO-101 follower and leader on macOS at
1 Mbaud: `probe` on every joint and logged `excite` runs at 50 Hz with 1.9 ms jitter and no overruns
([docs/BENCHMARKS.md](docs/BENCHMARKS.md#first-runs-on-a-real-so-101-macos-feetech-at-1-mbaud)). The first
run found the arm left holding after exit; `run` and `probe` now move it home slowly, back, and switch
it off. `DynamixelBus` has not driven real servos yet. A policy on real servos is v0.1.

Open Duck Mini (simulation): upstream's pretrained walking policy runs in MuJoCo through the
sim2servo loop and walks forward about 0.9 m in 10 s without falling
([examples/open_duck](examples/open_duck/README.md)). The model and policy are downloaded locally,
not shipped. Not run on a real duck.

Performance: in simulation on a laptop, a Python loop with absolute deadlines keeps time as well as
the C++ loop ([docs/BENCHMARKS.md](docs/BENCHMARKS.md)). The Pi Zero 2W comparison (v0.2) decides
whether there is a performance case. Until then sim2servo makes no speed claim.

## Build from source

Needs CMake 3.20+, a C++17 compiler and Python 3.11+, on Linux or macOS. Windows (MSVC, x64) builds
without the serial buses; CMake also downloads the pinned MuJoCo release zip for its `mujoco.lib`,
since the Windows `mujoco` wheel ships `mujoco.dll` without an import library.

```bash
pip install mujoco==4.1.0     # MuJoCo headers and library (or set MUJOCO_DIR)
cmake -S . -B build -DSIM2SERVO_WERROR=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

| CMake option | Default | Notes |
|---|---|---|
| `SIM2SERVO_WITH_MUJOCO` | ON | |
| `SIM2SERVO_WITH_ONNX` | ON | downloads a pinned ONNX Runtime |
| `SIM2SERVO_WITH_FEETECH` | ON (OFF on Windows) | Linux and macOS; on macOS the port is opened without the SDK's Linux-only baud rates |
| `SIM2SERVO_WITH_DYNAMIXEL` | ON (OFF on Windows) | Linux and macOS |

Layout: `core/` C++ library, `python/` bindings and CLI, `ros2/` ROS 2 package, `robots/` YAML configs, `examples/beam/`
training and policy, `tests/` Catch2 and pytest, `benchmarks/` loop timing.

## ROS 2

`ros2/sim2servo_ros` is a ros2_control package for ROS 2 Jazzy: a hardware interface on any sim2servo
bus and a controller that runs an ONNX policy with the same observation and action mapping as `run`.
It is a separate CMake project that builds the core from this tree; the core does not need ROS.

```bash
source /opt/ros/jazzy/setup.bash
pip install --break-system-packages mujoco==4.1.0
colcon build --base-paths ros2
source install/setup.bash
ros2 launch sim2servo_ros so101.launch.py log_csv:=run.csv            # MujocoBus, beam policy
ros2 launch sim2servo_ros so101.launch.py bus:=feetech port:=/dev/ttyACM0 policy:=false
```

- Hardware params in the URDF `<ros2_control>` tag: `config` (robot YAML), `bus` (`mujoco`,
  `feetech`, `dynamixel`), `port`, `log_csv`. Joint names come from the YAML.
- Controller params: `robot_config`, `policy`, `update_rate` ([config/so101_controllers.yaml](ros2/sim2servo_ros/config/so101_controllers.yaml)).
- `log_csv` is written in the `run` CSV format when the hardware is deactivated or unloaded.
- `--base-paths ros2` keeps colcon to the ROS package.
- `bash ros2/ci.sh` in a `ros:jazzy-ros-base` container builds the package and runs the launch test.
- Tested in simulation only; not run on hardware.

## Roadmap

| Version | Scope | Target |
|---|---|---|
| v0.0 | Loop, MujocoBus, ONNX, export and calibrate with ActuatorID, Feetech and Dynamixel buses, CI | Dec 2026 |
| v0.1 | SO-101 on hardware: started (probe and excite on both arms, Dec 2026). Next: run logs fitted by ActuatorID, a policy on the arm, beam trials | Apr 2027 |
| v0.2 | Pi Zero 2W timing against a Python loop with servos on the bus. Open Duck Mini config | Jun 2027 |
| v0.3 | ROS 2 package: ros2_control hardware interface and policy controller. Started: runs on MujocoBus in a ros:jazzy container, untested on hardware | Summer 2027 |

Success test: someone else plugs in their SO-101, records with `run`, fits with ActuatorID and runs
their policy on the calibrated sim within 10 minutes.

## Related work

sim2servo builds on existing servo access rather than replacing it.

- [FTServo_Linux](https://github.com/ftservo/FTServo_Linux) (MIT) and
  [DynamixelSDK](https://github.com/ROBOTIS-GIT/DynamixelSDK) (Apache-2.0): the vendor SDKs the buses wrap.
  Both are built unmodified from pinned sources. On macOS, FTServo_Linux gets two compile definitions
  (`B500000`, `B1000000`) so it compiles; FeetechBus opens the port itself there
  ([docs/DESIGN.md](docs/DESIGN.md)).
- [feetech_ros2_driver](https://github.com/ros-physical-ai/feetech_ros2_driver),
  [sts_hardware_interface](https://github.com/adityakamath/sts_hardware_interface) and
  [so101-ros2](https://so101-ros2.readthedocs.io): ros2_control for Feetech servos and the SO-101.
- [LeRobot](https://github.com/huggingface/lerobot): Python motor buses for SO-101, LeKiwi and Koch.
- [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime): Python runtime for
  Open Duck Mini, ONNX policy at 50 Hz.
- [ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl): actuator calibration from logs,
  the other half of this workflow.

What sim2servo adds is the shared loop for sim and hardware, per-tick timestamps, logs in
ActuatorID's format, and calibrated actuators loaded back into the sim.

## License

MIT, see [LICENSE](LICENSE).
