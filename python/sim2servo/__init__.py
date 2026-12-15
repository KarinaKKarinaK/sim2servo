"""Run MuJoCo-trained policies on Feetech servo robots, and feed the real delay back into the sim.

    from sim2servo import Robot
    Robot("so101", port="/dev/ttyACM0").run("beam.onnx", hz=50)   # hardware (Linux)
    Robot("so101").run("beam.onnx", hz=50)                        # simulation (MujocoBus)
"""

import tomllib
from pathlib import Path

import mujoco  # noqa: F401  the extension links the libmujoco shipped in this package

from . import _core

__version__ = "0.0.1"
__all__ = ["Robot", "export", "robot_config_path", "ROBOTS"]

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
    """A robot from its YAML file. With a port it drives Feetech servos, without one MuJoCo."""

    def __init__(self, robot, port=None, model=None, command_delay=0.0, realtime=False):
        self.config = _core.load_config(str(robot_config_path(robot)))
        if model is not None:
            self.config.sim_model = str(Path(model).resolve())
        self.simulated = port is None
        if self.simulated:
            self._robot = _core.Robot.sim(self.config, command_delay, realtime)
        else:
            self._robot = _core.Robot.hardware(self.config, port)

    def run(self, policy, hz=None, duration=10.0, log=None):
        """Run an ONNX policy at a fixed rate. Returns the result; writes a CSV if `log` is set."""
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


def export(probe, model, out):
    """Write the delay from a probe TOML into a MuJoCo model. Returns the values written."""
    with open(probe, "rb") as f:
        data = tomllib.load(f)
    delay = data["delay"]["mean"]
    low, high = data["randomization"]["delay_min"], data["randomization"]["delay_max"]
    _core.export_delay(str(model), str(out), delay, low, high)
    return {"delay": delay, "range": (low, high)}
