# Design

Short technical notes for v0.0. Code: `core/`.

sim2servo is the deployment side: one loop for sim and hardware, a log of every tick in
ActuatorID's CSV format, and ActuatorID's fitted values loaded into the sim. Calibration (fitting
gain, damping, friction, delay, acceleration limit) is ActuatorID's job, not sim2servo's.

## Loop

`run_loop` (core/src/loop.cpp) runs on one thread: sleep until the deadline, read, compute, write,
log. Deadlines are absolute, `t0 + k / rate`, so sleep errors do not accumulate. If a tick runs past
the next deadline it counts as an overrun and the loop moves to the next free deadline instead of
running late ticks back to back; a run with overruns has fewer ticks than `duration * rate`.

The log and timing buffers are reserved before the loop starts. Nothing touches the disk inside the
loop; the CSV is written after the run. Bus::num_sensors() sizes the sensor buffers
too, so a running loop does not allocate (tests/test_loop.cpp counts operator new calls).

Real-time setup is opt-in: `realtime: true` in the robot YAML, `sim2servo run --realtime`, or
`Robot(..., realtime=True)`. On Linux, before each run, `setup_realtime` (core/src/realtime.cpp)
calls `mlockall(MCL_CURRENT | MCL_FUTURE)` and prefaults the stack, sets SCHED_FIFO priority
`realtime_priority` (default 80) on the calling thread and pins it to `realtime_cpu` (default: the
last core, so boot with `isolcpus=3` on a 4-core Pi). A step that is not permitted prints a warning
and the run goes on. Grant the rights with `@realtime - rtprio 95` and `@realtime - memlock
unlimited` in /etc/security/limits.conf, or CAP_SYS_NICE and CAP_IPC_LOCK. It does nothing on
macOS. A simulated robot with `realtime` set is paced by the wall clock, so it never spins at FIFO
priority. Under ros2_control use the controller_manager's own `thread_priority`, `lock_memory` and
`cpu_affinity` parameters instead.

## Clock

The loop never reads the system clock. It takes a `Clock`:

- `SteadyClock`: `std::chrono::steady_clock`, zero at start. Used on hardware. On Linux
  `sleep_until` calls `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`, so the wake-up time is the
  deadline itself even if the thread is preempted before it goes to sleep; macOS uses
  `std::this_thread::sleep_until`. `SteadyClock(spin_s)` sleeps until `spin_s` before the deadline
  and busy-waits the rest (try 200e-6). Off by default: it trades one busy core for less wake-up
  jitter.
- MujocoBus's sim clock: `now()` is `mjData::time`, `sleep_until(t)` steps the physics until `t`.
  A simulated run is deterministic and faster than real time. Periods that are not a multiple of the
  physics timestep jitter by up to one timestep.
- MujocoBus's realtime clock (`MujocoBusOptions::realtime`): `now()` is the steady clock,
  `sleep_until(t)` steps the physics forward by the same amount of time and then sleeps until `t`.
  Used to measure loop timing in simulation (docs/BENCHMARKS.md).
- `ManualClock`: moves only when a test says so. The loop tests script read and compute durations
  with it.

## Timestamps

Per tick the loop records `t_read` (midpoint of the read call) and `t_write` (when the write call
returned), plus the duration of read, compute and write. For a Feetech sync read the servos sample
their position while the request is on the bus, so the midpoint is a better estimate than either
end. Its error is bounded by half the read duration, which `probe` reports.

## Command-to-motion onset (probe)

`probe` is a quick timing check, not a calibration. It holds all joints and steps one joint by
+-amplitude several times. For each step:

- t_command is the `t_write` of the tick that changed the goal.
- The onset is the first time the measured position moves more than a threshold from where it was
  at the command, linearly interpolated between samples (and from the command time if the previous
  sample is before it).
- The threshold defaults to max(3 x the position noise while holding, 1.5 encoder ticks).

Reported: mean, std, min, max over steps, plus the loop period, jitter and overruns of the run.
The probe TOML keeps these under `[delay]` and `[randomization]` for compatibility; they are onset
times.

Onset is not the actuator delay. It is dead time plus the time the actuator needs to move one
threshold, and on a servo that limits its acceleration the second part dominates. On the real
SO-101 motion starts 45 to 50 ms after a step, but the firmware ramps the goal at about 39 rad/s^2
(the same with the Acceleration register at 0 or 254), and ActuatorID fits delays of 0 to 24 ms
with that ramp modeled separately. Writing the onset into MuJoCo as `delay` would count the ramp
twice in a sim that also models it, and put it in the wrong place in one that does not. For sim
values, fit run logs with ActuatorID and use `export`.

Limits:

- In simulation, with a stiff position actuator and no acceleration limit, onset is close to the
  dead time: the sim tests measure a few ms with no injected delay and recover an injected 40 ms
  within 4 ms. On hardware it is not.
- Resolution is the loop period. Probe at a higher rate than the policy runs (default 100 Hz).
- Backlash, a joint at its limit, or a large load can hide the first motion.
- `xcorr_delay` (cross-correlation of command and position differences) works on any `run` log,
  but servo lag moves its peak, so it reads larger than the onset. It is a check only.

## MuJoCo export

`sim2servo export --from my_arm.toml --model in.xml --out out.xml` reads ActuatorID's values file
(one `[[joint]]` table per joint) in Python and calls `export_actuatorid`
(core/src/mujoco_export.cpp). It loads the model with MuJoCo's spec API, applies the mapping of
ActuatorID's `actuatorid.sim.apply_values`, compiles to check, and saves with `mj_saveXML`. Each
actuator whose target joint has values gets:

| ActuatorID | MuJoCo |
|---|---|
| `kp` | actuator `gainprm[0]`, `biasprm[1] = -kp` |
| `kv` | actuator `biasprm[2] = -kv` |
| `limit` | actuator `forcerange = [-limit, limit]`, `forcelimited` |
| `delay` | actuator `delay`, `nsample = ceil(delay / timestep) + 1` (only if delay > 0) |
| `damping` | joint `damping` |
| `friction` | joint `frictionloss` |
| `armature` | joint `armature` |
| `acceleration` | not a MuJoCo field: `<numeric name="sim2servo_acceleration_<joint>">` |

`kp_load` (load-dependent gain) and `heldout_mrad` (fit score) are not written; ActuatorID's own
MuJoCo export leaves them out too. MuJoCo writes numbers with 6 significant digits, so values come
back rounded to that; the output loads to the same model as ActuatorID's `write_calibrated`
(`test_export_matches_actuatorid`, run when `actuatorid` is importable). Like ActuatorID's copy,
write the output next to the input if the model references meshes by relative path.

The actuators must be position actuators (gain and bias as `<position>` sets them), as ActuatorID
assumes. Isaac Lab and mjlab configs are ActuatorID's job (`actuatorid-export`).

`export_delay` and `delay_snippet` still exist in C++ and the bindings for writing a known delay
(tests use them), but the CLI no longer writes probe results into a model.

## Firmware servo model

ActuatorID's opt-in firmware model (`actuatorid-calibrate --actuator firmware`, a values file with
`model = "firmware"`, a `[registers]` table and `[[joint]]` rows) has no MuJoCo actuator form, so
`export` refuses it. MujocoBus runs it instead: `Robot("so101", model=..., firmware="my_arm.toml")`
in Python, `sim2servo run --firmware my_arm.toml`, or `MujocoBusOptions::firmware` in C++.
`sim2servo.load_firmware` reads the file (Python `tomllib`, as `load_actuatorid` does).

`FirmwareLoop` (core/firmware.hpp, no MuJoCo dependency) is ActuatorID's `simulate_firmware` loop one
tick at a time: acceleration ramp, delay interpolated between ticks, error in whole encoder counts
(round half to even), dead zone, `P * e / 4 + D * de / 8` with `de` refreshed every `d_period`
ticks, start-force bias, torque limit register, then motor torque `clamp(tau * duty - kemf * v, ±limit)`
at the nominal voltage. It does not allocate per tick.

MujocoBus with firmware values:

| ActuatorID | MuJoCo |
|---|---|
| actuator | torque motor: gain 1, no bias, no control or force limit, gear 1, no actuator delay |
| `armature` | joint `armature` |
| `damping` + `kemf` | joint `damping`, so MuJoCo integrates the back-EMF implicitly; the bus adds `kemf * v` back to the torque, which leaves `tau * duty` while the motor is not saturated |
| `friction` | joint `frictionloss` (ActuatorID smooths Coulomb friction with `tanh`) |
| `delay`, registers | in `FirmwareLoop`, on the commands |

The loop ticks once every `1 ms / timestep` physics steps and holds its torque in between, so the
timestep must be 1 ms or 1 ms divided by a whole number; others are refused. Commands are held
between writes. The `sim2servo_acceleration_<joint>` numerics are ignored: the ramp comes from the
registers.

Parity (tests/test_firmware.cpp, fixtures in tests/data from ActuatorID's Julia `simulate_firmware`
at 1 kHz samples): on the SO-101 with the follower's registers, a 10 ms delay and a step in every
joint, the drive of `FirmwareLoop` equals ActuatorID's on all 2400 joint ticks (400 ticks, 6 joints). On one hinge
(`firmware_one_joint.xml`, Euler at 1 ms, the step `simulate_firmware` takes) MujocoBus follows the
Julia trajectory to 3e-16 rad over 1.2 s, with a 3.5 ms delay. On an arm the rigid-body dynamics
are MuJoCo's, and friction differs as above, so the match is then not to rounding.

## Buses

`Bus` has three methods: `num_joints`, `read(Reading&)`, `write(goal)`. Units are radians and
radians per second in the joint frame of the YAML; offset and sign conversion live in `units.hpp`.

- `MujocoBus` maps each YAML joint to a MuJoCo joint and actuator of the same name, starts from the
  `home` keyframe if present, and can add a transport delay to writes for testing. A model from
  `export` loads like any other (`run --model`, `probe --model`, `Robot(..., model=...)`, or
  `sim.model` in the YAML). At start, each delayed actuator's history is filled with its home
  command, as ActuatorID's `sim.prime` does; otherwise MuJoCo feeds zeros for the length of the
  delay and the arm drops. A joint with a `sim2servo_acceleration_<joint>` numeric has its command
  ramped every physics step at that limit, the same update as ActuatorID's `FirmwareRamp`, before
  MuJoCo's actuator delay.
- `FeetechBus` wraps Feetech's FTServo_Linux SDK (MIT, fetched at a pinned commit and checksum):
  one sync read of position and speed (4 bytes from address 56) and one sync write of goal positions
  per tick. A failed read throws, which stops the run. Linux and macOS; run on a real SO-101 on macOS.
  The SDK does all byte I/O through virtual methods (`writeSCS`, `readSCS`, `rFlushSCS`,
  `wFlushSCS`). A second constructor takes an SDK object by reference, so `tests/test_feetech.cpp`
  overrides those methods with fake servos and checks the real packets: ping and torque enable,
  sync read decoding (sign bit, offsets), sync write encoding and clamping, and errors for a
  missing reply or a bad checksum. Timing and bus electrical behavior are not covered.
  `SCSerial::end()` in the SDK never closes the port (it sets `fd` to -1 first), so FeetechBus
  closes it itself.
  macOS: `SCSerial::begin` uses `B500000` and `B1000000`, which macOS termios does not have. The SDK
  sources stay unpatched; cmake/Dependencies.cmake defines those two names to their numeric rate
  for the SDK target only, so it compiles, and FeetechBus never calls `begin` on macOS. It opens the
  port with `open_serial_macos` (core/src/serial_latency.cpp): raw 8N1 like the SDK, `tcsetattr`
  at 9600, then `IOSSIOSPEED` for the real rate (1 Mbaud), as DynamixelSDK's `port_handler_mac`
  does. Rates up to 230400 go through `tcsetattr` directly. The SDK then does its I/O on that fd
  unchanged. On macOS `tests/test_feetech.cpp` also opens an `openpty` pair: raw 8N1 at 115200,
  the `IOSSIOSPEED` failure named (a pseudo-terminal does not support it; a USB adapter does), and
  a missing port. 1 Mbaud on a real adapter has run on macOS ([BENCHMARKS.md](BENCHMARKS.md)).
- `DynamixelBus` wraps ROBOTIS' DynamixelSDK 4.1.0 (Apache-2.0, fetched at a pinned commit and
  checksum) for Dynamixel X-series servos on Protocol 2.0. Addresses are from the X-series control
  table: Drive Mode 10, Operating Mode 11, Torque Enable 64, Profile Acceleration 108, Profile
  Velocity 112, Goal Position 116, Present Velocity 128, Present Position 132. Per tick: one
  `GroupSyncRead` of 8 bytes from 128 (velocity and position, signed 32-bit) and one
  `GroupSyncWrite` of goal positions, 4096 counts per turn, goals clamped to 0..4095. The sync read
  request goes out through `GroupSyncRead::txPacket` and the replies are read one by one with
  `readRx`, as `GroupSyncRead::rxPacket` does, so a timeout, bad CRC or servo error names the
  servo. The SDK allocates a packet buffer per transfer. Timestamps come from the loop, as for
  `FeetechBus`.
  At connect it pings each servo, refuses operating modes other than 3 (position), 4 (extended
  position) and 5 (current-based position), reads Drive Mode, Profile Acceleration and Profile
  Velocity, and enables torque. It writes no EEPROM register; set the mode with Dynamixel Wizard
  or LeRobot. The profile is how the firmware shapes each goal, the Dynamixel counterpart of the
  STS acceleration ramp, so `Robot::hardware` prints one line per servo to stderr with the raw
  values and, for a velocity-based profile, rad/s^2 (214.577 rev/min^2 per unit) and rad/s
  (0.229 rev/min per unit); for a time-based profile (Drive Mode bit 2) the values are ms. Keep
  that output with the run log. It is not in the CSV.
  `tests/test_dynamixel.cpp` passes a fake `PortHandler` (the SDK's virtual port seam) that parses
  each packet and answers from a register map. It checks the packets the SDK builds against the
  Protocol 2.0 examples in the ROBOTIS e-manual (ping, read, write, sync read, sync write; CRC-16
  computed independently), then the bus: connect, profile decoding, mode check, sync read decoding
  (sign, extended position below 0), sync write encoding and clamping, and errors for a missing
  reply, a bad CRC and a hardware error alert. Untested on hardware.

## Serial latency

A USB serial adapter buffers bytes before passing them on, which caps every read-write round trip.
When FeetechBus or DynamixelBus opens a port on Linux it tries, best effort, to lower that, and
logs each step to stderr (`reduce_serial_latency`, core/src/serial_latency.cpp):

- FTDI adapters (`ttyUSB*`, driver `ftdi_sio`): sets
  `/sys/bus/usb-serial/devices/ttyUSBx/latency_timer` from the default 16 ms to 1 ms. The file is
  usually root-only, so make it permanent with a udev rule instead:

  ```bash
  echo 'ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"' \
    | sudo tee /etc/udev/rules.d/99-ftdi-latency.rules && sudo udevadm control --reload
  # one-off, until unplugged:
  echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
  ```

- Any tty: sets `ASYNC_LOW_LATENCY` with `TIOCSSERIAL` (what `setserial /dev/ttyUSB0 low_latency`
  does). Drivers that do not support it, such as `cdc_acm` (`ttyACM*`), log "not supported"; that is
  expected. CH34x adapters (the Waveshare board for the SO-101) have no `latency_timer`.

On macOS, FeetechBus asks the driver for 1 ms receive latency with `IOSSDATALAT` on the open port
and logs whether it was accepted. DynamixelBus does not (DynamixelSDK opens the port).

USB full-speed polls every 1 ms, so expect about 1 to 2 ms per transaction whatever the settings.
Also check the servos' Return Delay Time register.

## Policy

`Policy` maps a float observation to a float action. `OnnxPolicy` runs ONNX Runtime on one thread
with fixed input `[1, n]` and output `[1, m]`. `PolicyController` builds the observation from the
YAML inputs (`position:`, `velocity:`, `action:`, `sensor:`) and maps the action to goals:
`home + action_scale * action`, clamped to the joint limits.

`ExciteController` (`run --policy excite`) needs no policy file and no inputs. It is a controller,
not an ONNX model, because a multisine needs time and an ONNX policy is stateless with no time
input. Every joint gets `home` plus five sines (0.25, 0.6, 1.1, 1.7, 2.6 Hz) of amplitude
`excite.amplitude / 5` (YAML, default 0.05 rad, at most 0.5), so the offset never exceeds
`excite.amplitude`. Schroeder phases keep the peak down and a per-joint phase term keeps the joints
from moving in lockstep. The amplitude fades in over 1 s, so the run starts at home, and goals are
clamped to the limits. Use it to log a hardware run for ActuatorID without sensors.

## ROS 2 (ros2_control)

`ros2/sim2servo_ros` puts a `Bus` behind ros2_control. It adds the core with `add_subdirectory`
and links it statically; MuJoCo and ONNX Runtime are installed next to the plugin.

- `Sim2servoSystem` (`hardware_interface::SystemInterface`) owns one `Bus`, chosen by the URDF
  hardware param `bus`. The URDF joints must be the YAML joints; order may differ and is mapped by
  name. Per joint it exports a `position` command and `position` and `velocity` states. With
  MujocoBus each `sensor:<name>` policy input is also a state interface `<name>/value`; the
  hardware buses have none, so the beam policy runs in simulation only, as with `run`.
- `read()` is `Bus::read`; `write()` is `Bus::write` with every goal clamped to the YAML limits,
  and the measured position for a joint with no command yet (NaN). On activation the commands are
  set to the measured positions.
- Timing belongs to the controller manager, not `run_loop`. With MujocoBus, `read()` first steps
  the physics by the controller manager period, so simulated time follows the wall clock. On
  hardware the loop timing is the controller manager's; sim2servo's timing claims do not carry over.
- The tick log uses `t_read` (midpoint of `Bus::read`) and `t_write` (after `Bus::write`) from
  MujocoBus's clock or a steady clock, the same columns as `run`. Rows are reserved at activation
  (`log_max_ticks`, default 100000) and written on deactivate or unload, never inside `read`/`write`.
- `PolicyController` (`controller_interface::ControllerInterface`) wraps
  `sim2servo::PolicyController`: it builds a `Reading` from the state interfaces, calls `update`,
  and writes the goals to the position commands at the controller's `update_rate`.
