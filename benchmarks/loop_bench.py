"""Loop timing: sim2servo's C++ loop vs plain Python loops, same beam policy, same MuJoCo model.

    python benchmarks/loop_bench.py [--duration 30] [--rates 50 200]

Each variant runs in its own process (the onnxruntime wheel and sim2servo's ONNX Runtime are
different versions) and is paced by the wall clock:

- cpp:        sim2servo.Robot("so101", realtime=True).run(...). Absolute deadlines; the physics
              for one period is stepped in the time the loop would otherwise sleep.
- python:     the usual Python runtime loop (Open Duck Mini runtime style): read, infer, step the
              physics, then time.sleep(max(0, period - took)).
- python-abs: the same Python work with absolute deadlines and the cpp loop's overrun rule.

All three log the midpoint of the read as the tick time; the stats below come from the
differences of those times, computed the same way for every variant.
Needs: pip install . onnxruntime numpy
"""

import argparse
import json
import platform
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MODEL = ROOT / "robots/models/so101_beam.xml"
POLICY = ROOT / "examples/beam/beam.onnx"
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ACTION_SCALE = 0.3  # robots/so101.yaml
WRIST_LIMITS = (-1.66, 1.66)


def run_cpp(hz, duration):
    import sim2servo

    result = sim2servo.Robot("so101", realtime=True).run(POLICY, hz=hz, duration=duration)
    return list(result.t_read), int(result.timing["overruns"])


def python_setup():
    import mujoco
    import onnxruntime as ort

    m = mujoco.MjModel.from_xml_path(str(MODEL))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    session = ort.InferenceSession(str(POLICY), providers=["CPUExecutionProvider"])
    return mujoco, m, d, session


def python_tick(mujoco, m, d, session, substeps, wrist_q, wrist_v, wrist_act, ball_pos, ball_vel):
    obs = np.array([[d.sensordata[ball_pos], d.sensordata[ball_vel], d.qpos[wrist_q],
                     d.qvel[wrist_v]]], dtype=np.float32)
    action = session.run(None, {"obs": obs})[0][0, 0]
    d.ctrl[wrist_act] = np.clip(ACTION_SCALE * action, *WRIST_LIMITS)
    for _ in range(substeps):
        mujoco.mj_step(m, d)


def run_python(hz, duration, absolute):
    mujoco, m, d, session = python_setup()
    period = 1.0 / hz
    substeps = round(period / m.opt.timestep)
    wrist = m.joint("wrist_flex")
    args = (mujoco, m, d, session, substeps, wrist.qposadr[0], wrist.dofadr[0],
            m.actuator("wrist_flex").id, m.sensor("ball_pos").adr[0], m.sensor("ball_vel").adr[0])
    ticks = int(duration * hz)
    t_read = []
    overruns = 0
    t0 = time.perf_counter()
    k = 0
    while k < ticks:
        if absolute:
            delay = t0 + k * period - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
        start = time.perf_counter()
        t_read.append(start - t0)  # the read is a few array lookups; start is its midpoint
        python_tick(*args)
        end = time.perf_counter()
        took = end - start
        k += 1
        if absolute:
            if end > t0 + k * period:
                overruns += 1
                k = int(np.ceil((end - t0) / period))
        else:
            if took > period:
                overruns += 1
            time.sleep(max(0.0, period - took))
    return t_read, overruns


def stats(t_read, overruns, hz):
    periods = np.diff(np.asarray(t_read)) * 1e3
    return {
        "hz": hz,
        "ticks": len(t_read),
        "mean_ms": float(periods.mean()),
        "std_ms": float(periods.std()),
        "p99_ms": float(np.percentile(periods, 99)),
        "max_ms": float(periods.max()),
        "overruns": overruns,
    }


def child(variant, hz, duration):
    if variant == "cpp":
        t_read, overruns = run_cpp(hz, duration)
    else:
        t_read, overruns = run_python(hz, duration, absolute=variant == "python-abs")
    print(json.dumps(stats(t_read, overruns, hz)))


def versions():
    out = subprocess.run([sys.executable, "-c",
                          "import mujoco, onnxruntime, numpy, sim2servo;"
                          "print(mujoco.__version__, onnxruntime.__version__, numpy.__version__,"
                          " sim2servo.__version__)"], capture_output=True, text=True, check=True)
    mj, ort, npv, s2s = out.stdout.split()
    cpu = platform.processor()
    if sys.platform == "darwin":
        cpu = subprocess.run(["sysctl", "-n", "machdep.cpu.brand_string"], capture_output=True,
                             text=True).stdout.strip()
    return (f"{cpu}, {platform.system()} {platform.release()} ({platform.machine()}), "
            f"Python {platform.python_version()}, mujoco {mj}, onnxruntime (Python) {ort}, "
            f"numpy {npv}, sim2servo {s2s}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--rates", type=float, nargs="+", default=[50.0, 200.0])
    parser.add_argument("--child", nargs=2, metavar=("VARIANT", "HZ"))
    args = parser.parse_args()
    if args.child:
        child(args.child[0], float(args.child[1]), args.duration)
        return

    print(versions())
    print(f"{args.duration:g} s per run\n")
    print("| Loop | Rate | Ticks | Period mean (ms) | Std (ms) | p99 (ms) | Max (ms) | Overruns |")
    print("|---|---|---|---|---|---|---|---|")
    for hz in args.rates:
        for variant in ("cpp", "python", "python-abs"):
            out = subprocess.run([sys.executable, __file__, "--duration", str(args.duration),
                                  "--child", variant, str(hz)],
                                 capture_output=True, text=True, check=True)
            s = json.loads(out.stdout.strip().splitlines()[-1])
            print(f"| {variant} | {hz:g} Hz | {s['ticks']} | {s['mean_ms']:.3f} | "
                  f"{s['std_ms']:.3f} | {s['p99_ms']:.3f} | {s['max_ms']:.3f} | "
                  f"{s['overruns']} |", flush=True)


if __name__ == "__main__":
    main()
