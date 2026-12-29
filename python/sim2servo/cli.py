"""sim2servo command-line tool: run policies on servo robots or MuJoCo, log every tick, export fitted values.

    sim2servo run    --robot so101 --policy beam.onnx     # run a policy at a fixed rate, log every tick
    sim2servo run    --robot so101 --policy excite --port /dev/tty.usbmodem1  # log ActuatorID data
    sim2servo export --from my_arm.toml --to mujoco --model so101.xml --out so101_cal.xml
    sim2servo export --from library:sts3215-follower --model so101.xml   # ActuatorID library entry
    sim2servo probe  --robot so101 --port /dev/ttyACM0   # quick check: loop timing, motion onset

Without --port, probe and run use the robot's MuJoCo model (MujocoBus), or --model.
my_arm.toml comes from ActuatorID fitted on run logs: `sim2servo calibrate --logs runs/` runs
actuatorid-calibrate if the actuatorid package is installed.

Results go to stdout, notes and errors to stderr. Colour only on a terminal, never with NO_COLOR
set; FORCE_COLOR turns it on anywhere.
"""

import argparse
import importlib.util
import os
import sys
import traceback
from pathlib import Path

from . import Robot, __version__, export

ISSUES = "https://github.com/KarinaKKarinaK/sim2servo/issues"
QUIET = False


# Terminal output: a few helpers, standard library only.

def _color(stream):
    if os.environ.get("NO_COLOR"):
        return False
    if os.environ.get("FORCE_COLOR", "0") not in ("", "0"):
        return True
    return bool(getattr(stream, "isatty", lambda: False)()) and os.environ.get("TERM") != "dumb"


def _style(text, code, stream):
    return f"\x1b[{code}m{text}\x1b[0m" if _color(stream) else text


def _fields(pairs):
    """(label, text) pairs as aligned lines, the result block of a command."""
    size = max(len(k) for k, _ in pairs)
    return "\n".join(f"  {k:<{size}}  {v}" for k, v in pairs)


def _note(text):
    if not QUIET:
        print(f"{_style('note:', '36', sys.stderr)} {text}", file=sys.stderr)


def _header():
    if not QUIET:
        print(_style(f"sim2servo {__version__}", "1", sys.stderr), file=sys.stderr)


def _error(message, hint=None):
    print(f"{_style('error:', '1;31', sys.stderr)} {message}", file=sys.stderr)
    if hint:
        print(f"{_style('hint:', '36', sys.stderr)} {hint}", file=sys.stderr)
    return 2


class _Parser(argparse.ArgumentParser):
    def __init__(self, *args, **kwargs):
        kwargs.setdefault("formatter_class", argparse.RawDescriptionHelpFormatter)
        super().__init__(*args, **kwargs)

    def error(self, message):
        raise SystemExit(_error(message, f"see '{self.prog} --help'"))


def _ms(seconds, digits=2):
    return f"{seconds * 1e3:.{digits}f} ms"


# Commands.

def _robot(args, **kwargs):
    if args.port is None:
        _note(f"no --port given: using the MuJoCo model {args.model}" if args.model else
              f"no --port given: using the MuJoCo model of '{args.robot}'")
    return Robot(args.robot, port=args.port, model=args.model, **kwargs)


def _probe(args):
    _header()
    robot = _robot(args, command_delay=args.inject_delay)
    result = robot.probe(args.joint, args.amplitude, args.steps, args.hold, args.hz,
                         out=args.out, log=args.log)
    t = result.timing
    print(_fields([
        ("joint", f"{result.joint}, {len(result.samples)} steps"),
        ("onset", f"{_ms(result.delay_mean, 1)} (min {_ms(result.delay_min, 1)}, max {_ms(result.delay_max, 1)})"),
        ("period", _ms(t["period_mean"])),
        ("jitter", _ms(t["period_std"], 3)),
        ("overruns", t["overruns"]),
        ("wrote", f"{args.out}, {args.log}"),
    ]))
    _note("onset includes the servo's acceleration ramp; it is not the actuator delay (fit that with ActuatorID)")


def _export(args):
    out = Path(args.out) if args.out else Path(args.model).with_name(f"{Path(args.model).stem}_calibrated.xml")
    joints = export(args.source, args.model, out)
    print(_fields([("calibrated", f"{len(joints)} joints: {', '.join(joints)}"), ("wrote", out)]))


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
    print(_fields([("rewrote", f"{copy} for sim2servo: {len(joints)} joints, acceleration limits included")]))
    return 0


def _run(args):
    _header()
    robot = _robot(args, realtime=args.realtime, firmware=args.firmware)
    result = robot.run(args.policy, hz=args.hz, duration=args.duration, log=args.log)
    t = result.timing
    print(_fields([
        ("ticks", result.ticks),
        ("period", _ms(t["period_mean"])),
        ("jitter", _ms(t["period_std"], 3)),
        ("overruns", t["overruns"]),
        ("wrote", args.log),
    ]))


HINTS = {"pip install actuatorid": "pip install actuatorid", "doesn't exist": "check the path", "No such file": "check the path",
         "no robot file": "check the path"}


def _parser():
    parser = _Parser(prog="sim2servo", description="Run policies on servo robots or MuJoCo, log every tick, export fitted values.",
                     epilog="examples:\n"
                            "  sim2servo run --robot so101 --policy examples/beam/beam.onnx --duration 10\n"
                            "  sim2servo probe --robot so101 --port /dev/ttyACM0\n"
                            "  sim2servo export --from my_arm.toml --model so101.xml --out so101_cal.xml\n\n"
                            f"Report problems at {ISSUES}")
    parser.add_argument("--version", action="version", version=f"sim2servo {__version__}")
    quiet = "print the results only: no header or notes"
    parser.add_argument("-q", "--quiet", action="store_true", help=quiet)
    common = argparse.ArgumentParser(add_help=False)
    # SUPPRESS keeps a -q given before the command from being reset by the subcommand's default.
    common.add_argument("-q", "--quiet", action="store_true", default=argparse.SUPPRESS, help=quiet)
    sub = parser.add_subparsers(dest="command", required=True, metavar="COMMAND")
    parser.commands = sub.choices

    p = sub.add_parser("probe", parents=[common], help="quick timing check: loop period, jitter, motion onset",
                       description="Quick timing check: loop period, jitter and command-to-motion onset of one joint.",
                       epilog="examples:\n  sim2servo probe --robot so101                    # the MuJoCo model\n"
                              "  sim2servo probe --robot so101 --port /dev/ttyACM0 --joint elbow_flex")
    target = p.add_argument_group("robot")
    target.add_argument("--robot", required=True, help="bundled robot name or YAML path")
    target.add_argument("--port", help="serial port; omit to use the MuJoCo model")
    target.add_argument("--model", help="MuJoCo XML instead of the robot's sim model")
    step = p.add_argument_group("steps")
    step.add_argument("--joint", default="", help="joint to step (default: first policy output)")
    step.add_argument("--amplitude", type=float, default=0.1, help="step size, rad (default 0.1)")
    step.add_argument("--steps", type=int, default=6, help="number of steps (default 6)")
    step.add_argument("--hold", type=float, default=1.0, help="time between steps, s (default 1)")
    step.add_argument("--hz", type=float, default=100.0, help="loop rate, Hz (default 100)")
    step.add_argument("--inject-delay", type=float, default=0.0, help="simulation only: added command delay, s")
    out = p.add_argument_group("output")
    out.add_argument("--out", default="probe.toml", help="summary TOML (default probe.toml)")
    out.add_argument("--log", default="probe.csv", help="per-tick CSV (default probe.csv)")
    p.set_defaults(func=_probe)

    e = sub.add_parser("export", parents=[common], help="write ActuatorID's fitted values into a MuJoCo model",
                       description="Write ActuatorID's fitted values into a MuJoCo model.",
                       epilog="examples:\n  sim2servo export --from my_arm.toml --model so101.xml --out so101_cal.xml\n"
                              "  sim2servo export --from library:sts3215-follower --model so101.xml")
    e.add_argument("--from", dest="source", required=True, help="ActuatorID values TOML, or a library entry such as library:sts3215-follower")
    e.add_argument("--to", choices=["mujoco"], default="mujoco", help="target (default mujoco)")
    e.add_argument("--model", required=True, help="MuJoCo XML to calibrate")
    e.add_argument("--out", help="output XML (default: <model>_calibrated.xml next to the model)")
    e.set_defaults(func=_export)

    c = sub.add_parser("calibrate", parents=[common], help="fit run logs with ActuatorID (needs the actuatorid package)",
                       description="Fit run logs with ActuatorID (actuatorid-calibrate); needs the actuatorid package.",
                       epilog="examples:\n  sim2servo calibrate --logs runs --out my_arm\n"
                              "  sim2servo calibrate --logs runs --out my_arm --model robots/models/so101_beam.xml")
    c.add_argument("--logs", required=True, help="folder of run CSVs; sorted by name, the last is the test")
    c.add_argument("--out", default="my_arm", help="path of ActuatorID's output files, without the ending (default my_arm)")
    c.add_argument("--model", help="MuJoCo XML: also write a calibrated copy, <out>_model.xml next to it")
    c.set_defaults(func=_calibrate)

    r = sub.add_parser("run", parents=[common], help="run an ONNX policy (or excite) at a fixed rate",
                       description="Run an ONNX policy (or excite) at a fixed rate and log every tick.",
                       epilog="examples:\n  sim2servo run --robot so101 --policy examples/beam/beam.onnx --duration 10\n"
                              "  sim2servo run --robot so101 --port /dev/ttyACM0 --policy excite --duration 60 --log runs/excite_1.csv")
    target = r.add_argument_group("robot")
    target.add_argument("--robot", required=True, help="bundled robot name or YAML path")
    target.add_argument("--port", help="serial port; omit to use the MuJoCo model")
    target.add_argument("--model", help="MuJoCo XML instead of the robot's sim model, e.g. from export")
    target.add_argument("--firmware", help="simulation only: ActuatorID firmware-model values TOML; the joints then run "
                                           "the STS3215 position loop at 1 kHz (needs a 1 ms timestep; "
                                           "the bundled so101 has a 1 ms model)")
    loop = r.add_argument_group("loop")
    loop.add_argument("--policy", required=True,
                      help="ONNX file, or 'excite': small multisine around home on every joint "
                           "(peak excite.amplitude from the robot YAML, default 0.05 rad)")
    loop.add_argument("--hz", type=float, help="loop rate, Hz (default: rate_hz from the robot YAML)")
    loop.add_argument("--duration", type=float, default=10.0, help="run time, s (default 10)")
    loop.add_argument("--realtime", action="store_true",
                      help="Linux: mlockall, SCHED_FIFO, CPU pinning (warns if not permitted); "
                           "simulation: pace by the wall clock")
    r.add_argument_group("output").add_argument("--log", default="run.csv", help="per-tick CSV (default run.csv)")
    r.set_defaults(func=_run)
    return parser


def main(argv=None):
    global QUIET
    parser = _parser()
    args, extra = parser.parse_known_args(argv)
    if extra:  # name the subcommand in the hint, not the top-level parser
        parser.commands[args.command].error(f"unrecognized arguments: {' '.join(extra)}")
    QUIET = args.quiet
    try:
        status = args.func(args)
    except (RuntimeError, ValueError, OSError) as err:  # a wrong file, port or flag: no traceback
        message = str(err)
        return _error(message, next((h for k, h in HINTS.items() if k in message), None))
    except KeyboardInterrupt:
        _error("interrupted")
        return 130
    except Exception:
        traceback.print_exc()
        print(f"\nThis is a bug in sim2servo {__version__}. Please report it with the output above: {ISSUES}", file=sys.stderr)
        return 1
    return status or 0


if __name__ == "__main__":
    sys.exit(main())
