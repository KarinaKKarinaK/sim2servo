# sim2servo

Run MuJoCo-trained policies on Feetech servo robots, and feed the real delay back into the sim.

![Beam policy balancing a ball in MuJoCo](docs/beam.gif)

The beam policy in simulation (MuJoCo, 50 Hz); the ball gets a push halfway through. The hardware
video comes with v0.1.

```bash
sim2servo probe  --robot so101 --port /dev/ttyACM0   # measure loop timing + command-to-motion delay
sim2servo export --from probe.toml --to mujoco        # write the delay settings into the MuJoCo model
sim2servo run    --robot so101 --policy beam.onnx     # run the policy at a fixed rate, log everything
```

```python
from sim2servo import Robot
Robot("so101", port="/dev/ttyACM0").run("beam.onnx", hz=50)
```

Leave out `--port` (or `port=`) and the same commands run against the robot's MuJoCo model.

## Status

v0.0, pre-hardware. Nothing has been run on a real robot yet. What works today, in simulation and
in CI: the fixed-rate loop, `MujocoBus`, ONNX policies, `probe`, `export`, and the beam example.
`FeetechBus` compiles on Linux against Feetech's SDK and is tested against fake servos at the
packet level, but not on real servos.

## What it does

sim2servo is a small C++17 runtime with Python bindings for robots built from Feetech STS3215
servos (SO-101, LeKiwi, Open Duck Mini).

- **One loop for sim and real.** `FeetechBus` (serial servos) and `MujocoBus` (simulation) share one
  `Bus` interface. The loop reads, runs the policy, and writes at a fixed rate, and timestamps
  every read and write.
- **probe** steps one joint and measures loop period, jitter, overruns and the delay from each
  command write to the first detected motion.
- **export** writes that delay into the MuJoCo model (actuator `delay` and `nsample`) plus a
  randomization range (`<numeric name="sim2servo_delay_range">`), so training sees the delay the
  robot has.
- **run** logs a CSV with `t`, `command_<joint>` and `angle_<joint>` columns, the format
  [ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl) fits.
- **A robot is one YAML file**: servo IDs, offsets, limits, policy inputs and outputs, rate.
  See [robots/so101.yaml](robots/so101.yaml).

Design notes (timing, clocks, timestamps, delay estimation and its limits):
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
`SIM2SERVO_WITH_FEETECH` (ON on Linux; Feetech's SDK uses Linux-only baud rate constants).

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
| v0.0 | Skeleton, MujocoBus, ONNX loop in sim, CI | Dec 2026 / Jan 2027 |
| v0.1 | FeetechBus on hardware, probe + export on a real SO-101 follower, beam trials | Apr 2027 |
| v0.2 | Open Duck Mini config; stock Python runtime vs sim2servo timing on a Pi Zero 2W | Jun 2027 |
| v0.3 | ROS 2 package (ros2_control hardware interface + policy controller) | Summer 2027 |

Success test: someone else plugs in their SO-101 and gets a calibrated MuJoCo model within
10 minutes.

## Relation to ActuatorID.jl

[ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl) fits actuator models (gains,
friction, delay) offline from logs. sim2servo is the deployment side: it runs on the robot,
measures timing and delay, and writes logs ActuatorID.jl reads. No Julia needed here.

## Related work

Servo access for these robots exists; sim2servo builds on it rather than replacing it.

- [ftservo/FTServo_Linux](https://github.com/ftservo/FTServo_Linux): Feetech's C++ SDK (MIT).
  `FeetechBus` wraps it. [adityakamath/SCServo_Linux](https://github.com/adityakamath/SCServo_Linux)
  is a documented fork.
- [ros-physical-ai/feetech_ros2_driver](https://github.com/ros-physical-ai/feetech_ros2_driver)
  (BSD-3) and [adityakamath/sts_hardware_interface](https://github.com/adityakamath/sts_hardware_interface)
  (Apache-2.0): ros2_control hardware interfaces for Feetech servos.
  [so101-ros2](https://so101-ros2.readthedocs.io) has an SO-101 ros2_control setup.
- [LeRobot](https://github.com/huggingface/lerobot): Python Feetech motor bus used by SO-100/SO-101
  and LeKiwi.
- [apirrone/Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime): Python
  runtime for Open Duck Mini; servos through `rustypot` at 1 Mbaud, ONNX policy at 50 Hz.

What sim2servo adds: one loop shared by simulation and hardware, timestamps on every read and
write, and a measured command-to-motion delay written back into the MuJoCo model with a
randomization range. Whether this is faster than the Python runtimes on a Pi Zero 2W is not
measured yet (v0.2). On a laptop in simulation it is not: see [docs/BENCHMARKS.md](docs/BENCHMARKS.md).

## License

MIT, see [LICENSE](LICENSE).
