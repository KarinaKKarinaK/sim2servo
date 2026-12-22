"""One control loop for MuJoCo and Feetech or Dynamixel servo robots, logged for ActuatorID.

    from sim2servo import Robot, export
    Robot("so101", port="/dev/ttyACM0").run("beam.onnx", hz=50, log="run.csv")  # hardware
    export("my_arm.toml", "so101.xml", "so101_cal.xml")       # ActuatorID values -> MuJoCo model
    export("library:sts3215-follower", "so101.xml", "so101_cal.xml")  # ActuatorID library entry
    Robot("so101", model="so101_cal.xml").run("beam.onnx", hz=50)  # simulation (MujocoBus)
"""

import os
import sys
import tomllib
from pathlib import Path

import mujoco  # the extension links the libmujoco shipped in this package

if sys.platform == "win32":
    # Windows does not search other packages for an extension's DLLs; mujoco.dll is in mujoco's.
    os.add_dll_directory(os.path.dirname(mujoco.__file__))

from . import _core

__version__ = "0.0.2"
__all__ = ["Robot", "export", "load_actuatorid", "values_path", "robot_config_path", "ROBOTS"]

ROBOTS = Path(__file__).parent / "robots"


def robot_config_path(robot):
    """Path of a robot YAML: a file path, or the name of a bundled robot such as "so101"."""
    path = Path(robot)
    if path.suffix in (".yaml", ".yml"):
        if not path.exists():
            raise FileNotFoundError(path)
        return path
    bundled = ROBOTS / f"{robot}.yaml"
    if not bundled.exists():
        names = ", ".join(sorted(p.stem for p in ROBOTS.glob("*.yaml")))
        raise FileNotFoundError(f"no robot '{robot}'; bundled robots: {names}")
    return bundled


class Robot:
    """A robot from its YAML file. With a port it drives the servos, without one MuJoCo.

    realtime=True (or `realtime: true` in the YAML) paces a simulation by the wall clock and, on
    Linux, sets up mlockall, SCHED_FIFO and CPU pinning before each run (a warning, not an error,
    if not permitted). The run thread keeps that priority and pinning afterwards.
    """

    def __init__(self, robot, port=None, model=None, command_delay=0.0, realtime=False):
        self.config = _core.load_config(str(robot_config_path(robot)))
        if realtime:
            self.config.realtime = True
        if model is not None:
            self.config.sim_model = str(Path(model).resolve())
        self.simulated = port is None
        if self.simulated:
            self._robot = _core.Robot.sim(self.config, command_delay, realtime)
        else:
            self._robot = _core.Robot.hardware(self.config, port)

    def run(self, policy, hz=None, duration=10.0, log=None):
        """Run an ONNX policy, or "excite" (small multisine around home, no policy file), at a
        fixed rate. Returns the result; writes a CSV if `log` is set."""
        result = self._robot.run(str(policy), float(hz or self.config.rate_hz), float(duration))
        if log is not None:
            result.write_csv(str(log))
        return result

    def probe(self, joint="", amplitude=0.1, steps=6, hold=1.0, hz=100.0, out=None, log=None):
        """Step one joint and measure command-to-motion delay and loop timing."""
        result = self._robot.probe(joint, float(amplitude), int(steps), float(hold), float(hz))
        if out is not None:
            Path(out).write_text(result.to_toml())
        if log is not None:
            result.write_csv(str(log))
        return result


ACTUATORID_FIELDS = ("kp", "kv", "damping", "friction", "limit", "delay", "armature")
LIBRARY_PREFIX = "library:"


def values_path(values):
    """Path of an ActuatorID values file: a file path, or a library entry such as
    "library:sts3215-follower", resolved through the installed actuatorid package."""
    if not str(values).startswith(LIBRARY_PREFIX):
        return Path(values)
    try:
        from actuatorid import library
    except ImportError:
        raise RuntimeError(f"{values} is an ActuatorID library entry, which needs the actuatorid package: "
                           "pip install actuatorid (or pass the path of a values .toml)") from None
    return Path(library.path(str(values)))


def load_actuatorid(values):
    """The [[joint]] tables of an ActuatorID values file (actuatorid-calibrate's my_arm.toml) or of a
    library entry ("library:sts3215-follower"). Entries without `acceleration`, such as the "-noramp"
    ones, get no firmware ramp."""
    values = values_path(values)
    with open(values, "rb") as f:
        data = tomllib.load(f)
    if not isinstance(data.get("joint"), list):
        if "delay" in data:
            raise ValueError(f"{values} is a probe file. Probe measures command-to-motion onset, which "
                             "includes the servo's acceleration ramp and is not the actuator delay. "
                             "Fit run logs with ActuatorID (actuatorid-calibrate) and export its .toml.")
        raise ValueError(f"{values}: no [[joint]] tables; expected an ActuatorID values file")
    joints = []
    for table in data["joint"]:
        missing = [k for k in ("name", *ACTUATORID_FIELDS) if k not in table]
        if missing:
            raise ValueError(f"{values}: joint {table.get('name', '?')} has no {', '.join(missing)}")
        v = _core.ActuatorValues()
        v.joint = table["name"]
        for k in ACTUATORID_FIELDS:
            setattr(v, k, float(table[k]))
        v.acceleration = float(table.get("acceleration", float("inf")))
        joints.append(v)
    return joints


def export(values, model, out):
    """Write a calibrated copy of a MuJoCo model from an ActuatorID values file or library entry, with the mapping of
    ActuatorID's own export (actuatorid.sim.apply_values). Acceleration limits, which MuJoCo has no
    field for, go into custom numerics that MujocoBus applies. Returns the joints written."""
    return _core.export_actuatorid(str(model), str(out), load_actuatorid(values))
