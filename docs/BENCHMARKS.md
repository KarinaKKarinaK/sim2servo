# Benchmarks

## Loop timing in simulation: C++ loop vs Python loops

Script: [benchmarks/loop_bench.py](../benchmarks/loop_bench.py). The beam policy
(`examples/beam/beam.onnx`) controls `robots/models/so101_beam.xml`, paced by the wall clock, for
30 s per run. Three loops:

- **cpp**: `sim2servo.Robot("so101", realtime=True).run(...)`. The C++ `run_loop` with absolute
  deadlines and ONNX Runtime on one thread. The physics for one period is stepped in the time the
  loop would otherwise sleep (`MujocoBusOptions::realtime`).
- **python**: the loop the Python robot runtimes use (Open Duck Mini runtime style): read, run the
  policy with the `onnxruntime` wheel, step the physics, then `time.sleep(max(0, period - took))`.
- **python-abs**: the same Python work with absolute deadlines and the cpp loop's overrun rule.

Every loop logs the midpoint of its read as the tick time. Period stats are over the differences of
those times, computed the same way for all three. Overruns: ticks whose work ran past the next
deadline (python: work longer than one period). Each run is a separate process.

```bash
pip install . onnxruntime numpy
python benchmarks/loop_bench.py --duration 30
```

### Results

Apple M5 (10 cores), macOS (Darwin 25.5.0, arm64), Python 3.14.2, mujoco 4.1.0, onnxruntime
(Python) 1.32.0, ONNX Runtime (C++) 1.23.2, numpy 2.5.5, sim2servo 0.0.1. On AC power.

The machine was heavily loaded during this run (load average 94 to 133 on 10 cores, from other
jobs). A plain `time.sleep` loop alone showed about 4.8 ms std at 50 Hz under the same load, so most
of the jitter below is the OS scheduler, not the loop. Numbers on an idle machine will be lower.

| Loop | Rate | Ticks | Period mean (ms) | Std (ms) | p99 (ms) | Max (ms) | Overruns |
|---|---|---|---|---|---|---|---|
| cpp | 50 Hz | 1497 | 20.041 | 4.808 | 29.706 | 41.771 | 3 |
| python | 50 Hz | 1500 | 25.621 | 3.307 | 30.103 | 54.213 | 0 |
| python-abs | 50 Hz | 1500 | 20.005 | 4.164 | 28.969 | 33.886 | 0 |
| cpp | 200 Hz | 5939 | 5.051 | 1.297 | 7.469 | 22.520 | 40 |
| python | 200 Hz | 6000 | 6.732 | 1.334 | 10.080 | 37.392 | 0 |
| python-abs | 200 Hz | 5971 | 5.025 | 1.169 | 7.427 | 18.849 | 23 |

### What this shows

- On a laptop, Python with absolute deadlines is as good as the C++ loop. The tick work here (a
  4-input linear policy and 10 or 2.5 ms of physics) is far below the period, so the language does
  not matter; jitter and the p99 come from the scheduler.
- The usual relative-sleep Python loop drifts: its mean period is 28% long at 50 Hz (25.6 ms, so
  39 Hz instead of 50) and 35% long at 200 Hz, because sleep overshoot and the tick work add up
  instead of being absorbed by a fixed deadline. That is a loop design issue, not a Python one.
- Its overrun count reads 0 because it never compares against a deadline; the late ticks show up
  in the mean period instead.
- Under this load neither loop holds 200 Hz cleanly (p99 near 7.5 ms against a 5 ms period).

Not measured here: servo I/O, a slow CPU, real-time scheduling. The comparison that matters for
sim2servo is on a Pi Zero 2W with servos on the bus; that is v0.2.

## First runs on a real SO-101 (macOS, Feetech at 1 Mbaud)

SO-101 follower and leader (STS3215 servos), USB serial adapter, MacBook (Apple M5), `FeetechBus` with
`IOSSIOSPEED` at 1 Mbaud and 1 ms read latency, 2026-12-15.

| Measurement | Value |
|---|---|
| Sync read of 3 servos, mean / max | 0.74 ms / 2.9 ms |
| Sync write, mean / max | 0.03 ms / 0.2 ms |
| `run --policy excite`, 6 joints at 50 Hz, 30 s: period mean / std / max | 20.0 / 1.9 / 27.1 ms, 0 overruns |
| `probe` at 100 Hz, 349 ticks | 1 overrun |

`sim2servo probe` (8 steps of 0.05 rad per joint, time from the step command to the first encoder
movement past the noise threshold), ms, mean of 8:

| Joint | Follower | Leader |
|---|---|---|
| shoulder_pan | 46 | 22 |
| shoulder_lift | 39 | 58 |
| elbow_flex | 68 | 33 |
| wrist_flex | 60 | 20 |
| wrist_roll | 51 | 16 |
| gripper | 52 | 13 |

The two arms of the same kit differ by 2 to 4 times on most joints, so a single delay value for
"the SO-101" is not enough; `probe` measures it per arm. These delays include the servo firmware's
acceleration ramp, so they are longer than the pure transport delay.
