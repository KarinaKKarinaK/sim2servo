# sim2servo

One control loop for MuJoCo and Feetech or Dynamixel servo robots: it logs every tick for ActuatorID and runs
the sim with ActuatorID's calibrated actuators.

![Beam policy balancing a ball in MuJoCo](docs/beam.gif)

The beam policy in simulation (MuJoCo, 50 Hz); the ball gets a push halfway through. The hardware
video comes with v0.1.

```bash
sim2servo run    --robot so101 --port /dev/ttyACM0 --policy beam.onnx   # fixed-rate loop, logs run.csv
sim2servo calibrate --logs runs/ --out my_arm   # runs actuatorid-calibrate (pip install actuatorid)
sim2servo export --from my_arm.toml --to mujoco --model so101.xml --out so101_cal.xml
sim2servo run    --robot so101 --model so101_cal.xml --policy beam.onnx # same loop, calibrated sim
sim2servo probe  --robot so101 --port /dev/ttyACM0   # quick timing check: period, jitter, onset
```

```python
from sim2servo import Robot
Robot("so101", port="/dev/ttyACM0").run("beam.onnx", hz=50)
```

Leave out `--port` (or `port=`) and the same commands run against the robot's MuJoCo model.

## Status

v0.0, pre-hardware. sim2servo itself has not run on a real robot yet. What works today, in
simulation and in CI: the fixed-rate loop, `MujocoBus`, ONNX policies, `probe`, `export`, and the
beam example.
`FeetechBus` compiles on Linux against Feetech's SDK and is tested against fake servos at the
packet level, but not on real servos. `DynamixelBus` compiles on Linux and macOS against ROBOTIS'
DynamixelSDK and is tested the same way, also not on real servos.

## Supported hardware

Feetech STS and Dynamixel X-series. Neither has run on hardware with sim2servo yet.

| Servos | Bus | Robots | Platforms | Tested on hardware |
|---|---|---|---|---|
| Feetech STS3215 (STS/SMS protocol) | `FeetechBus` | SO-101, LeKiwi, Open Duck Mini | Linux | no |
| Dynamixel X-series (XL330, XL430, XM430), Protocol 2.0 | `DynamixelBus` | Koch v1.1, WidowX, OpenManipulator | Linux, macOS | no |

Pick the bus in the robot YAML with `bus: {type: feetech}` (the default) or `bus: {type: dynamixel}`.
[robots/koch_follower.yaml](robots/koch_follower.yaml) is a Koch v1.1 follower config from
LeRobot's IDs; its limits are placeholders and it is unverified.

## What it does

sim2servo is the deployment side of a sim-to-real setup for robots built from Feetech STS3215
servos (SO-101, LeKiwi, Open Duck Mini) or Dynamixel X-series servos (Koch v1.1): a small C++17 runtime with Python bindings.
[ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl) is the calibration side.

- **One loop for sim and real.** `FeetechBus` and `DynamixelBus` (serial servos) and `MujocoBus`
  (simulation) share one `Bus` interface. The loop reads, runs the policy, and writes at a fixed rate, and timestamps
  every read and write.
- **run** logs every tick as a CSV with `t`, `command_<joint>` and `angle_<joint>` columns, the
  format ActuatorID fits.
- **export** reads ActuatorID's fitted values (`my_arm.toml`) and writes a calibrated copy of the
  MuJoCo model, with the same mapping ActuatorID's own export uses. `run --model` and
  `Robot(..., model=...)` then run the sim on it.
- **probe** is a quick timing check: it steps one joint and reports loop period, jitter, overruns
  and the time from each command write to the first detected motion (onset). Onset is not the
  actuator delay: on the SO-101 motion starts 45 to 50 ms after a step, but most of that is the
  servo firmware's acceleration ramp (about 39 rad/s^2), not dead time. ActuatorID fits the delay
  and the acceleration limit separately (fitted delays 0 to 24 ms); use it for calibration.
- **A robot is one YAML file**: servo IDs, offsets, limits, policy inputs and outputs, rate.
  See [robots/so101.yaml](robots/so101.yaml).

Design notes (timing, clocks, timestamps, what probe measures and its limits, export mapping):
[docs/DESIGN.md](docs/DESIGN.md).

## Install

Needs CMake 3.20+, a C++17 compiler, Python 3.11+. macOS and Linux.

```bash
pip install .            # builds the C++ core; downloads pinned ONNX Runtime and yaml-cpp
```

C++ only, with tests:

```bash
pip install mujoco==4.1.0    # MuJoCo headers and library come from this wheel (or set MUJOCO_DIR)
cmake -S . -B build -DSIM2SERVO_WERROR=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

CMake options: `SIM2SERVO_WITH_MUJOCO` (ON), `SIM2SERVO_WITH_ONNX` (ON),
`SIM2SERVO_WITH_FEETECH` (ON on Linux; Feetech's SDK uses Linux-only baud rate constants),
`SIM2SERVO_WITH_DYNAMIXEL` (ON; Linux and macOS).

## Beam example

[examples/beam](examples/beam): a simplified SO-101 balances a ball on a beam held in the gripper.
`train.py` trains a linear policy in MuJoCo and exports `beam.onnx`; the C++ test suite runs that
file through the same loop and checks the ball stays on the beam.

```bash
pip install ".[train]"
python examples/beam/train.py
sim2servo run --robot so101 --policy examples/beam/beam.onnx --duration 10
```

## Milestones

| Version | Scope | Target |
|---|---|---|
| v0.0 | Skeleton, MujocoBus, ONNX loop in sim, CI, export of ActuatorID values | Dec 2026 / Jan 2027 |
| v0.1 | FeetechBus on a real SO-101 follower: run logs fitted by ActuatorID, calibrated sim, beam trials | Apr 2027 |
| v0.2 | Pi Zero 2W timing, sim2servo vs a Python loop with absolute deadlines, servos on the bus; decides whether the C++ loop has a performance case. Open Duck Mini config | Jun 2027 |
| v0.3 | ROS 2 package (ros2_control hardware interface + policy controller) | Summer 2027 |

Success test: someone else plugs in their SO-101, records logs with `run`, fits them with
ActuatorID, and runs their policy on the calibrated sim within 10 minutes.

## Relation to ActuatorID.jl

[ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl) fits actuator models (gain,
damping, friction, armature, delay, acceleration limit) offline from logs. sim2servo runs the
loop, writes the logs ActuatorID reads, and loads ActuatorID's values into the sim. `export` needs
no Julia; fitting does.

## Related work

Servo access for these robots exists; sim2servo builds on it rather than replacing it.

- [ftservo/FTServo_Linux](https://github.com/ftservo/FTServo_Linux): Feetech's C++ SDK (MIT).
  `FeetechBus` wraps it. [adityakamath/SCServo_Linux](https://github.com/adityakamath/SCServo_Linux)
  is a documented fork.
- [ROBOTIS-GIT/DynamixelSDK](https://github.com/ROBOTIS-GIT/DynamixelSDK): ROBOTIS' SDK
  (Apache-2.0). `DynamixelBus` wraps its C++ part.
- [ros-physical-ai/feetech_ros2_driver](https://github.com/ros-physical-ai/feetech_ros2_driver)
  (BSD-3) and [adityakamath/sts_hardware_interface](https://github.com/adityakamath/sts_hardware_interface)
  (Apache-2.0): ros2_control hardware interfaces for Feetech servos.
  [so101-ros2](https://so101-ros2.readthedocs.io) has an SO-101 ros2_control setup.
- [LeRobot](https://github.com/huggingface/lerobot): Python Feetech and Dynamixel motor buses used
  by SO-100/SO-101, LeKiwi and Koch.
- [apirrone/Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime): Python
  runtime for Open Duck Mini; servos through `rustypot` at 1 Mbaud, ONNX policy at 50 Hz.

What sim2servo adds: one loop shared by simulation and hardware, timestamps on every read and
write, logs in ActuatorID's format, and ActuatorID's calibrated values loaded into the sim side.

Performance: on a laptop in simulation, a Python loop with absolute deadlines keeps time as well
as the C++ loop ([docs/BENCHMARKS.md](docs/BENCHMARKS.md)). Whether C++ helps on a Pi Zero 2W with
servos on the bus is not measured yet (v0.2); until then there is no performance claim.

## License

MIT, see [LICENSE](LICENSE).
