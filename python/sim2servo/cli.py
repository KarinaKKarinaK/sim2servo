"""sim2servo command-line tool.

    sim2servo probe  --robot so101 --port /dev/ttyACM0   # measure loop timing + command-to-motion delay
    sim2servo export --from probe.toml --to mujoco        # write the delay into the MuJoCo model
    sim2servo run    --robot so101 --policy beam.onnx     # run a policy at a fixed rate, log everything

Without --port, probe and run use the robot's MuJoCo model (MujocoBus).
"""

import argparse
import sys
import tomllib
from pathlib import Path

from . import Robot, _core, export, robot_config_path


def _robot(args, **kwargs):
    if args.port is None:
        print(f"no --port given: using the MuJoCo model of '{args.robot}'", file=sys.stderr)
    return Robot(args.robot, port=args.port, **kwargs)


def _probe(args):
    robot = _robot(args, command_delay=args.inject_delay)
    result = robot.probe(args.joint, args.amplitude, args.steps, args.hold, args.hz,
                         out=args.out, log=args.log)
    t = result.timing
    print(f"joint {result.joint}: delay {result.delay_mean * 1e3:.1f} ms "
          f"(min {result.delay_min * 1e3:.1f}, max {result.delay_max * 1e3:.1f}, "
          f"{len(result.samples)} steps)")
    print(f"loop: period {t['period_mean'] * 1e3:.2f} ms, jitter {t['period_std'] * 1e3:.3f} ms, "
          f"overruns {t['overruns']}")
    print(f"wrote {args.out}, {args.log}")


def _export(args):
    with open(args.source, "rb") as f:
        robot_name = tomllib.load(f)["robot"]
    model = Path(args.model) if args.model else Path(_core.load_config(str(robot_config_path(robot_name))).sim_model)
    out = Path(args.out) if args.out else Path(f"{model.stem}_delay.xml")
    values = export(args.source, model, out)
    low, high = values["range"]
    print(f"delay {values['delay'] * 1e3:.1f} ms, randomization range "
          f"[{low * 1e3:.1f}, {high * 1e3:.1f}] ms")
    print(f"wrote {out}")


def _run(args):
    robot = _robot(args)
    result = robot.run(args.policy, hz=args.hz, duration=args.duration, log=args.log)
    t = result.timing
    print(f"{result.ticks} ticks, period {t['period_mean'] * 1e3:.2f} ms, "
          f"jitter {t['period_std'] * 1e3:.3f} ms, overruns {t['overruns']}")
    print(f"wrote {args.log}")


def main(argv=None):
    parser = argparse.ArgumentParser(prog="sim2servo", description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("probe", help="measure loop timing and command-to-motion delay")
    p.add_argument("--robot", required=True, help="bundled robot name or YAML path")
    p.add_argument("--port", help="serial port; omit to use the MuJoCo model")
    p.add_argument("--joint", default="", help="joint to step (default: first policy output)")
    p.add_argument("--amplitude", type=float, default=0.1, help="step size in radians")
    p.add_argument("--steps", type=int, default=6)
    p.add_argument("--hold", type=float, default=1.0, help="seconds between steps")
    p.add_argument("--hz", type=float, default=100.0)
    p.add_argument("--inject-delay", type=float, default=0.0, help="simulation only, seconds")
    p.add_argument("--out", default="probe.toml")
    p.add_argument("--log", default="probe.csv")
    p.set_defaults(func=_probe)

    e = sub.add_parser("export", help="write the measured delay into a simulator model")
    e.add_argument("--from", dest="source", required=True, help="probe TOML")
    e.add_argument("--to", choices=["mujoco"], default="mujoco")
    e.add_argument("--model", help="MuJoCo XML (default: the robot's sim model)")
    e.add_argument("--out", help="output XML (default: <model>_delay.xml)")
    e.set_defaults(func=_export)

    r = sub.add_parser("run", help="run an ONNX policy at a fixed rate")
    r.add_argument("--robot", required=True)
    r.add_argument("--policy", required=True)
    r.add_argument("--port")
    r.add_argument("--hz", type=float, help="default: rate_hz from the robot YAML")
    r.add_argument("--duration", type=float, default=10.0)
    r.add_argument("--log", default="run.csv")
    r.set_defaults(func=_run)

    args = parser.parse_args(argv)
    try:
        args.func(args)
    except (RuntimeError, ValueError, FileNotFoundError) as err:
        print(f"sim2servo: {err}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
