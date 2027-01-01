"""One control loop for MuJoCo and Feetech or Dynamixel servo robots, logged for ActuatorID.

    from sim2servo import Robot, export
    Robot("so101", port="/dev/ttyACM0").run("beam.onnx", hz=50, log="run.csv")  # hardware
    export("my_arm.toml", "so101.xml", "so101_cal.xml")       # ActuatorID values -> MuJoCo model
    export("library:sts3215-follower", "so101.xml", "so101_cal.xml")  # ActuatorID library entry
    Robot("so101", model="so101_cal.xml").run("beam.onnx", hz=50)  # simulation (MujocoBus)
    Robot("so101", firmware="my_arm.toml").run("beam.onnx")  # firmware servo model, 1 ms bundled model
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

__version__ = "0.0.7"
__all__ = ["Robot", "export", "load_actuatorid", "load_firmware", "values_path", "robot_config_path", "ROBOTS"]

ROBOTS = Path(__file__).parent / "robots"


def robot_config_path(robot):
    """Path of a robot YAML: a file path, or the name of a bundled robot such as "so101"."""
    path = Path(robot)
    if path.suffix in (".yaml", ".yml"):
        if not path.exists():
            raise FileNotFoundError(f"no robot file {path}")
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

    firmware= (simulation only) takes an ActuatorID firmware-model values file (model = "firmware",
    from `actuatorid-calibrate --actuator firmware`): each joint's actuator then becomes a torque
    motor driven by the STS3215's own 1 kHz position loop, see `load_firmware`. The MuJoCo timestep
    must be 1 ms or 1 ms divided by a whole number. Without model=, a `<model>_1ms.xml` next to the
    robot's sim model is used if there is one, such as the bundled so101_beam_1ms.xml.
    """

    def __init__(self, robot, port=None, model=None, command_delay=0.0, realtime=False, firmware=None):
        self.config = _core.load_config(str(robot_config_path(robot)))
        if realtime:
            self.config.realtime = True
        if model is not None:
            self.config.sim_model = str(Path(model).resolve())
        elif firmware is not None and port is None and self.config.sim_model:
            fast = Path(self.config.sim_model)
            fast = fast.with_name(f"{fast.stem}_1ms.xml")
            if fast.exists():
                self.config.sim_model = str(fast)
        self.simulated = port is None
        if self.simulated:
            values = None if firmware is None else load_firmware(firmware)
            self._robot = _core.Robot.sim(self.config, command_delay, realtime, values)
        else:
            if firmware is not None:
                raise ValueError("firmware= models the servos in simulation; on hardware the servos run their own firmware")
            self._robot = _core.Robot.hardware(self.config, port)

    def run(self, policy, hz=None, duration=10.0, log=None):
        """Run an ONNX policy, or "excite" (small multisine around home, no policy file), at a
        fixed rate. Returns the result; writes a CSV if `log` is set."""
        result = self._robot.run(str(policy), float(self.config.rate_hz if hz is None else hz), float(duration))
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
    if data.get("model") == "firmware":
        raise ValueError(f"{values} holds ActuatorID firmware-model values, which have no MuJoCo actuator form; "
                         "simulate them with Robot(..., firmware=path) or actuatorid.sim.firmware_controller")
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


FIRMWARE_REGISTERS = ("P", "D", "bias", "dead_cw", "dead_ccw", "torque_limit", "acceleration")
FIRMWARE_FIELDS = ("tau", "kemf", "damping", "friction", "limit", "delay", "armature")


def load_firmware(values):
    """An ActuatorID firmware-model values file (model = "firmware", written by actuatorid.save_firmware
    or `actuatorid-calibrate --actuator firmware`) or library entry, for Robot(..., firmware=...):
    the registers of every joint from its [registers] table and the motor from its [[joint]] table."""
    values = values_path(values)
    with open(values, "rb") as f:
        data = tomllib.load(f)
    if data.get("model") != "firmware":
        raise ValueError(f"{values} holds no firmware-model values (model = \"firmware\"); "
                         "export a delayed PD fit with sim2servo export instead")
    registers, joints = data.get("registers", {}), data.get("joint", [])
    missing = [k for k in FIRMWARE_REGISTERS if not isinstance(registers.get(k), list) or len(registers[k]) != len(joints)]
    if missing:
        raise ValueError(f"{values}: [registers] needs one value per joint of {', '.join(missing)}")
    integral = registers.get("I", [0])
    if any(integral if isinstance(integral, list) else [integral]):
        raise ValueError(f"{values}: register I must be 0; the firmware model has no integral term")
    out = _core.FirmwareValues()
    out.d_period = int(registers.get("d_period", 10))
    if "counts" in registers:
        out.counts = float(registers["counts"])
    parsed = []
    for i, table in enumerate(joints):
        missing = [k for k in ("name", *FIRMWARE_FIELDS) if k not in table]
        if missing:
            raise ValueError(f"{values}: joint {table.get('name', '?')} has no {', '.join(missing)}")
        joint = _core.FirmwareJoint()
        joint.joint = table["name"]
        for k in FIRMWARE_REGISTERS:
            setattr(joint, k, float(registers[k][i]) if k == "acceleration" else int(registers[k][i]))
        for k in FIRMWARE_FIELDS:
            setattr(joint, k, float(table[k]))
        parsed.append(joint)
    out.joints = parsed
    return out
