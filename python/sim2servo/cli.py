"""sim2servo command-line tool.

    sim2servo run    --robot so101 --policy beam.onnx     # run a policy at a fixed rate, log every tick
    sim2servo run    --robot so101 --policy excite --port /dev/tty.usbmodem1  # log ActuatorID data
    sim2servo export --from my_arm.toml --to mujoco --model so101.xml --out so101_cal.xml
    sim2servo export --from library:sts3215-follower --model so101.xml   # ActuatorID library entry
    sim2servo probe  --robot so101 --port /dev/ttyACM0   # quick check: loop timing, motion onset

Without --port, probe and run use the robot's MuJoCo model (MujocoBus), or --model.
my_arm.toml comes from ActuatorID fitted on run logs: `sim2servo calibrate --logs runs/` runs
actuatorid-calibrate if the actuatorid package is installed.
"""

import argparse
import importlib.util
import sys
from pathlib import Path

from . import Robot, export


def _robot(args, **kwargs):
    if args.port is None:
        print(f"no --port given: using the MuJoCo model of '{args.robot}'", file=sys.stderr)
    return Robot(args.robot, port=args.port, model=args.model, **kwargs)


def _probe(args):
    robot = _robot(args, command_delay=args.inject_delay)
    result = robot.probe(args.joint, args.amplitude, args.steps, args.hold, args.hz,
                         out=args.out, log=args.log)
    t = result.timing
    print(f"joint {result.joint}: command-to-motion onset {result.delay_mean * 1e3:.1f} ms "
          f"(min {result.delay_min * 1e3:.1f}, max {result.delay_max * 1e3:.1f}, "
          f"{len(result.samples)} steps)")
    print("onset includes the servo's acceleration ramp; it is not the actuator delay "
          "(fit that with ActuatorID)")
    print(f"loop: period {t['period_mean'] * 1e3:.2f} ms, jitter {t['period_std'] * 1e3:.3f} ms, "
          f"overruns {t['overruns']}")
    print(f"wrote {args.out}, {args.log}")


def _export(args):
    out = Path(args.out) if args.out else Path(args.model).with_name(f"{Path(args.model).stem}_calibrated.xml")
    joints = export(args.source, args.model, out)
    print(f"calibrated {len(joints)} joints: {', '.join(joints)}")
    print(f"wrote {out}")


def _calibrate(args):
    logs = sorted(Path(args.logs).glob("*.csv"))
    if len(logs) < 2:
        raise ValueError(f"{args.logs}: need at least two run CSVs (the last one is kept out of the fit)")
    if importlib.util.find_spec("actuatorid") is None:
        raise RuntimeError("calibrate needs ActuatorID: pip install actuatorid "
                           "(https://github.com/KarinaKKarinaK/ActuatorID.jl)")
    from actuatorid.calibrate import main as actuatorid_calibrate

    extra = ["--model", args.model] if args.model else []
    status = actuatorid_calibrate([*map(str, logs), "--out", args.out, *extra])
    if status or not args.model:
        return status
    # ActuatorID's copy of the model keeps the acceleration limit only as a note in the .toml.
    # Rewrite the copy with sim2servo's export, which stores it where MujocoBus applies the ramp.
    copy = Path(args.model).with_name(f"{Path(args.out).name}_model.xml")
    joints = export(f"{args.out}.toml", args.model, copy)
    print(f"rewrote {copy} for sim2servo: {len(joints)} joints, acceleration limits included")
    return 0


def _run(args):
    robot = _robot(args, realtime=args.realtime, firmware=args.firmware)
    result = robot.run(args.policy, hz=args.hz, duration=args.duration, log=args.log)
    t = result.timing
    print(f"{result.ticks} ticks, period {t['period_mean'] * 1e3:.2f} ms, "
          f"jitter {t['period_std'] * 1e3:.3f} ms, overruns {t['overruns']}")
    print(f"wrote {args.log}")


def main(argv=None):
    parser = argparse.ArgumentParser(prog="sim2servo", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("probe", help="quick timing check: loop period, jitter, motion onset")
    p.add_argument("--robot", required=True, help="bundled robot name or YAML path")
    p.add_argument("--port", help="serial port; omit to use the MuJoCo model")
    p.add_argument("--model", help="MuJoCo XML instead of the robot's sim model")
    p.add_argument("--joint", default="", help="joint to step (default: first policy output)")
    p.add_argument("--amplitude", type=float, default=0.1, help="step size in radians")
    p.add_argument("--steps", type=int, default=6)
    p.add_argument("--hold", type=float, default=1.0, help="seconds between steps")
    p.add_argument("--hz", type=float, default=100.0)
    p.add_argument("--inject-delay", type=float, default=0.0, help="simulation only, seconds")
    p.add_argument("--out", default="probe.toml")
    p.add_argument("--log", default="probe.csv")
    p.set_defaults(func=_probe)

    e = sub.add_parser("export", help="write ActuatorID's fitted values into a MuJoCo model")
    e.add_argument("--from", dest="source", required=True, help="ActuatorID values TOML, or a library entry such as library:sts3215-follower")
    e.add_argument("--to", choices=["mujoco"], default="mujoco")
    e.add_argument("--model", required=True, help="MuJoCo XML to calibrate")
    e.add_argument("--out", help="output XML (default: <model>_calibrated.xml next to the model)")
    e.set_defaults(func=_export)

    c = sub.add_parser("calibrate", help="fit run logs with ActuatorID (needs the actuatorid package)")
    c.add_argument("--logs", required=True, help="folder of run CSVs; sorted by name, the last is the test")
    c.add_argument("--out", default="my_arm", help="path of ActuatorID's output files, without the ending")
    c.add_argument("--model", help="MuJoCo XML: also write a calibrated copy, <out>_model.xml next to it")
    c.set_defaults(func=_calibrate)

    r = sub.add_parser("run", help="run an ONNX policy (or excite) at a fixed rate")
    r.add_argument("--robot", required=True)
    r.add_argument("--policy", required=True,
                   help="ONNX file, or 'excite': small multisine around home on every joint "
                        "(peak excite.amplitude from the robot YAML, default 0.05 rad)")
    r.add_argument("--port")
    r.add_argument("--model", help="MuJoCo XML instead of the robot's sim model, e.g. from export")
    r.add_argument("--firmware", help="simulation only: ActuatorID firmware-model values TOML; the joints then run "
                                      "the STS3215 position loop at 1 kHz (needs a 1 ms timestep)")
    r.add_argument("--hz", type=float, help="default: rate_hz from the robot YAML")
    r.add_argument("--duration", type=float, default=10.0)
    r.add_argument("--log", default="run.csv")
    r.add_argument("--realtime", action="store_true",
                   help="Linux: mlockall, SCHED_FIFO, CPU pinning (warns if not permitted); "
                        "simulation: pace by the wall clock")
    r.set_defaults(func=_run)

    args = parser.parse_args(argv)
    try:
        status = args.func(args)
    except (RuntimeError, ValueError, FileNotFoundError) as err:
        print(f"sim2servo: {err}", file=sys.stderr)
        return 1
    return status or 0


if __name__ == "__main__":
    sys.exit(main())
