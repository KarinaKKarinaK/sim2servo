"""Python package tests. Everything runs on MujocoBus; no hardware needed."""

import csv
import re
import tomllib
from pathlib import Path

import mujoco
import numpy as np
import pytest

import sim2servo
from sim2servo import Robot, cli

ROOT = Path(__file__).resolve().parents[2]
POLICY = ROOT / "examples/beam/beam.onnx"


def test_build_features():
    assert sim2servo._core.has_mujoco
    assert sim2servo._core.has_onnx


def test_bundled_robots():
    assert sim2servo.robot_config_path("so101").exists()
    with pytest.raises(FileNotFoundError, match="bundled robots"):
        sim2servo.robot_config_path("no_such_robot")


def test_run_excite_needs_no_policy_file(tmp_path):
    log = tmp_path / "excite.csv"
    result = Robot("so101").run("excite", hz=50, duration=2.0, log=log)
    assert result.ticks == 100
    assert log.exists()


def test_run_writes_an_actuatorid_log(tmp_path):
    log = tmp_path / "run.csv"
    result = Robot("so101").run(POLICY, hz=50, duration=2.0, log=log)
    assert result.ticks == 100
    assert result.timing["overruns"] == 0
    with open(log) as f:
        header = next(csv.reader(f))
    assert header[:2] == ["t", "t_command"]
    assert "command_wrist_flex" in header and "angle_wrist_flex" in header
    # per-tick arrays: 6 joints, and the policy's 2 sensors (ball_pos, ball_vel); the ball starts at 0.08
    assert len(result.position) == len(result.goal) == 100 * 6
    assert len(result.sensors) == 100 * 2 and abs(result.sensors[0] - 0.08) < 1e-9


VALUES = ROOT / "tests/data/actuatorid_so101.toml"  # copied from ActuatorID.jl hardware/results
MODEL = sim2servo.ROBOTS / "models/so101_beam.xml"


def test_export_actuatorid_values(tmp_path):
    out = tmp_path / "cal.xml"
    joints = sim2servo.export(VALUES, MODEL, out)
    assert joints == ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    with open(VALUES, "rb") as f:
        fitted = {j["name"]: j for j in tomllib.load(f)["joint"]}
    m = mujoco.MjModel.from_xml_path(str(out))
    approx = lambda x: pytest.approx(x, rel=1e-5, abs=1e-12)  # MuJoCo writes 6 significant digits
    for name, v in fitted.items():
        a = m.actuator(name).id
        dof = m.joint(name).dofadr[0]
        assert m.actuator_gainprm[a, 0] == approx(v["kp"])
        assert m.actuator_biasprm[a, 1:3] == approx([-v["kp"], -v["kv"]])
        assert m.actuator_forcerange[a] == approx([-v["limit"], v["limit"]])
        assert m.dof_damping[dof] == approx(v["damping"])
        assert m.dof_frictionloss[dof] == approx(v["friction"])
        assert m.dof_armature[dof] == approx(v["armature"])
        assert m.actuator_delay[a] == approx(v["delay"])
        assert m.numeric(f"sim2servo_acceleration_{name}").data[0] == approx(v["acceleration"])


def test_export_matches_actuatorid(tmp_path):
    sim = pytest.importorskip("actuatorid.sim")
    sim2servo.export(VALUES, MODEL, tmp_path / "ours.xml")
    ours = mujoco.MjModel.from_xml_path(str(tmp_path / "ours.xml"))
    sim.write_calibrated(MODEL, tmp_path / "theirs.xml", VALUES)
    theirs = mujoco.MjModel.from_xml_path(str(tmp_path / "theirs.xml"))
    for field in ("actuator_gainprm", "actuator_biasprm", "actuator_forcerange", "actuator_delay",
                  "actuator_history", "dof_damping", "dof_frictionloss", "dof_armature"):
        assert (getattr(ours, field) == getattr(theirs, field)).all(), field


def test_export_rejects_a_probe_file(tmp_path):
    Robot("so101").probe(steps=2, hold=0.5, hz=250, out=tmp_path / "p.toml")
    with pytest.raises(ValueError, match="not the actuator delay"):
        sim2servo.export(tmp_path / "p.toml", MODEL, tmp_path / "out.xml")


def test_cli(tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    assert cli.main(["probe", "--robot", "so101", "--steps", "2", "--hold", "0.5"]) == 0
    assert cli.main(["export", "--from", str(VALUES), "--to", "mujoco", "--model", str(MODEL),
                     "--out", "cal.xml"]) == 0
    assert Path("cal.xml").exists()
    assert cli.main(["export", "--from", "probe.toml", "--model", str(MODEL), "--out", "x.xml"]) == 2
    assert cli.main(["run", "--robot", "so101", "--model", "cal.xml", "--policy", str(POLICY),
                     "--duration", "1"]) == 0
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "1"]) == 0
    assert re.search(r"^  ticks +50$", capsys.readouterr().out, re.M)
    assert cli.main(["run", "--robot", "so101", "--policy", "missing.onnx"]) == 2
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "0.2",
                     "--realtime"]) == 0
    assert "  period " in capsys.readouterr().out  # wall-clock paced: overruns vary


def test_calibrate_without_actuatorid(tmp_path, monkeypatch, capsys):
    import importlib.util
    real = importlib.util.find_spec
    monkeypatch.setattr(importlib.util, "find_spec", lambda name, *a: None if name == "actuatorid" else real(name, *a))
    for i in range(2):
        Robot("so101").run(POLICY, hz=50, duration=0.5, log=tmp_path / f"run{i}.csv")
    assert cli.main(["calibrate", "--logs", str(tmp_path)]) == 2
    assert "pip install actuatorid" in capsys.readouterr().err
    assert cli.main(["calibrate", "--logs", str(tmp_path / "empty")]) == 2


FOLLOWER = ROOT / "examples/so101_follower"  # ActuatorID 0.16 fit of an SO-101 follower


def test_export_actuatorid_016_values(tmp_path):
    # 0.16 writes heldout_mrad and an integer acceleration ("acceleration = 40")
    joints = sim2servo.export(FOLLOWER / "follower.toml", MODEL, tmp_path / "cal.xml")
    m = mujoco.MjModel.from_xml_path(str(tmp_path / "cal.xml"))
    for name in joints:
        assert m.numeric(f"sim2servo_acceleration_{name}").data[0] == 40.0


def _swing(model):
    result = Robot(FOLLOWER / "so101_wrist.yaml", model=model).run(FOLLOWER / "wrist_swing.onnx", duration=4)
    w = 3  # wrist_flex, of 6 joints
    goals = result.goal[w::6]
    flips = sum(1 for a, b in zip(goals, goals[1:]) if a != b)
    return flips, max(result.position[w::6]), min(result.position[w::6])


def test_follower_example_swings_slower_with_the_firmware_ramp(tmp_path):
    with open(FOLLOWER / "follower.toml", "rb") as f:
        table = tomllib.load(f)
    plain = tmp_path / "follower_plain.toml"
    plain.write_text("".join(f'[[joint]]\nname = "{j["name"]}"\n' + "".join(
        f"{k} = {v}\n" for k, v in j.items() if k not in ("name", "acceleration")) + "\n" for j in table["joint"]))
    sim2servo.export(FOLLOWER / "follower.toml", MODEL, tmp_path / "ramped.xml")
    sim2servo.export(plain, MODEL, tmp_path / "plain.xml")
    ramped_flips, ramped_max, ramped_min = _swing(tmp_path / "ramped.xml")
    plain_flips, plain_max, plain_min = _swing(tmp_path / "plain.xml")
    assert ramped_flips >= 6 and plain_flips >= 6           # it swings on both models
    assert ramped_max > 0.15 and ramped_min < -0.15
    assert ramped_flips < plain_flips                        # the ramp slows every reversal


def test_calibrate_with_model_writes_the_acceleration_limit(tmp_path, monkeypatch, capsys):
    import importlib.util
    import sys
    import types

    calls = []

    def fake_calibrate(argv):  # stands in for actuatorid-calibrate: writes <out>.toml
        calls.append(argv)
        out = argv[argv.index("--out") + 1]
        Path(f"{out}.toml").write_bytes((FOLLOWER / "follower.toml").read_bytes())
        model = Path(argv[argv.index("--model") + 1])
        model.with_name(f"{Path(out).name}_model.xml").write_text("<mujoco/>")  # no ramp in it
        return None

    package = types.ModuleType("actuatorid")
    module = types.ModuleType("actuatorid.calibrate")
    module.main = fake_calibrate
    package.calibrate = module
    monkeypatch.setitem(sys.modules, "actuatorid", package)
    monkeypatch.setitem(sys.modules, "actuatorid.calibrate", module)
    real = importlib.util.find_spec
    monkeypatch.setattr(importlib.util, "find_spec", lambda name, *a: object() if name == "actuatorid" else real(name, *a))
    (tmp_path / "logs").mkdir()
    for i in range(2):
        (tmp_path / "logs" / f"run{i}.csv").write_text("t\n")
    model = tmp_path / "so101.xml"
    model.write_bytes(MODEL.read_bytes())
    out = tmp_path / "my_arm"
    assert cli.main(["calibrate", "--logs", str(tmp_path / "logs"), "--out", str(out), "--model", str(model)]) == 0
    assert calls and "--model" in calls[0]
    m = mujoco.MjModel.from_xml_path(str(tmp_path / "my_arm_model.xml"))
    assert m.numeric("sim2servo_acceleration_wrist_flex").data[0] == 40.0
    assert "acceleration limits included" in capsys.readouterr().out


NORAMP = ROOT / "tests/data/actuatorid_sts3215_follower_noramp.toml"  # ActuatorID 0.19.2 library entry


@pytest.fixture
def fake_library(monkeypatch):
    """An actuatorid package whose library has a follower and a follower-noramp entry."""
    import sys
    import types
    files = {"sts3215-follower": FOLLOWER / "follower.toml", "sts3215-follower-noramp": NORAMP}

    def path(name):
        name = name.removeprefix("library:")
        if name not in files:
            raise ValueError(f"no library entry {name!r}")
        return files[name]

    package = types.ModuleType("actuatorid")
    package.library = types.SimpleNamespace(path=path)
    monkeypatch.setitem(sys.modules, "actuatorid", package)
    monkeypatch.setitem(sys.modules, "actuatorid.library", package.library)


def test_export_library_entries(tmp_path, fake_library):
    ramped = sim2servo.load_actuatorid("library:sts3215-follower")
    noramp = sim2servo.load_actuatorid("library:sts3215-follower-noramp")
    assert [v.acceleration for v in ramped] == [40.0] * 6
    assert all(v.acceleration == float("inf") for v in noramp)
    with open(NORAMP, "rb") as f:
        kp = {j["name"]: j["kp"] for j in tomllib.load(f)["joint"]}
    sim2servo.export("library:sts3215-follower-noramp", MODEL, tmp_path / "noramp.xml")
    m = mujoco.MjModel.from_xml_path(str(tmp_path / "noramp.xml"))
    for name, value in kp.items():
        assert m.actuator_gainprm[m.actuator(name).id, 0] == pytest.approx(value, rel=1e-5)
        assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, f"sim2servo_acceleration_{name}") == -1
    assert cli.main(["export", "--from", "library:sts3215-follower", "--model", str(MODEL),
                     "--out", str(tmp_path / "ramped.xml")]) == 0
    assert cli.main(["export", "--from", "library:nope", "--model", str(MODEL),
                     "--out", str(tmp_path / "x.xml")]) == 2


def test_library_entry_without_actuatorid(tmp_path, monkeypatch, capsys):
    import sys
    monkeypatch.setitem(sys.modules, "actuatorid", None)  # import fails as if not installed
    with pytest.raises(RuntimeError, match="pip install actuatorid"):
        sim2servo.load_actuatorid("library:sts3215-follower")
    assert cli.main(["export", "--from", "library:sts3215-follower", "--model", str(MODEL),
                     "--out", str(tmp_path / "x.xml")]) == 2
    assert "needs the actuatorid package" in capsys.readouterr().err


def test_real_library_entries(tmp_path):
    library = pytest.importorskip("actuatorid.library")
    for name in ("sts3215-follower", "sts3215-follower-noramp", "sts3215-leader-noramp"):
        if name not in library.entries():
            pytest.skip(f"actuatorid {name} entry needs actuatorid 0.19.2 or newer")
        assert len(sim2servo.export(f"library:{name}", MODEL, tmp_path / f"{name}.xml")) == 6


FIRMWARE = ROOT / "tests/data/firmware_so101.toml"  # actuatorid.save_firmware: SO-101 follower registers


def model_at_1ms(tmp_path):
    spec = mujoco.MjSpec.from_file(str(MODEL))
    spec.option.timestep = 0.001
    path = tmp_path / "so101_1ms.xml"
    path.write_text(spec.to_xml())
    return path


def test_firmware_values_load_and_refuse_export(tmp_path):
    values = sim2servo.load_firmware(FIRMWARE)
    assert [j.joint for j in values.joints][:2] == ["shoulder_pan", "shoulder_lift"]
    assert values.d_period == 10 and values.counts == pytest.approx(4096 / (2 * 3.141592653589793))
    assert [j.torque_limit for j in values.joints] == [1000] * 5 + [500]
    assert values.joints[1].P == 32 and values.joints[0].acceleration == 39.0
    with pytest.raises(ValueError, match="firmware_controller"):
        sim2servo.export(FIRMWARE, MODEL, tmp_path / "x.xml")
    with pytest.raises(ValueError, match="no firmware-model values"):
        sim2servo.load_firmware(VALUES)
    with pytest.raises(RuntimeError, match="1 ms"):
        Robot("so101", model=MODEL, firmware=FIRMWARE)  # a given model is used as is, and this one steps at 2 ms
    # I as one number instead of one per joint: refused with the same message, not a TypeError
    text = Path(FIRMWARE).read_text()
    scalar = tmp_path / "scalar_i.toml"
    scalar.write_text(re.sub(r"(?m)^I = \[.*\]$", "I = 3", text) if re.search(r"(?m)^I = \[", text) else text.replace("[registers]", "[registers]\nI = 3", 1))
    with pytest.raises(ValueError, match="register I must be 0"):
        sim2servo.load_firmware(scalar)


def test_run_with_the_firmware_model(tmp_path):
    model = model_at_1ms(tmp_path)
    result = Robot("so101", model=model, firmware=FIRMWARE).run("excite", hz=50, duration=2.0)
    stock = Robot("so101", model=model).run("excite", hz=50, duration=2.0)
    assert result.ticks == stock.ticks == 100
    position, goal = (np.reshape(x, (result.ticks, -1)) for x in (result.position, result.goal))
    gap = np.abs(position - goal)[50:].max()
    assert np.isfinite(position).all() and 0 < gap < 0.05, gap  # it follows the excite multisine
    assert np.abs(position - np.reshape(stock.position, (stock.ticks, -1))).max() > 1e-3
    assert cli.main(["run", "--robot", "so101", "--model", str(model), "--firmware", str(FIRMWARE),
                     "--policy", "excite", "--duration", "0.2", "--log", str(tmp_path / "run.csv")]) == 0


def test_firmware_run_on_the_bundled_robot(tmp_path):
    # without --model, so101 switches to its bundled 1 ms model
    robot = Robot("so101", firmware=FIRMWARE)
    assert Path(robot.config.sim_model).name == "so101_beam_1ms.xml"
    assert robot.run("excite", hz=50, duration=0.4).ticks == 20
    assert cli.main(["run", "--robot", "so101", "--firmware", str(FIRMWARE), "--policy", "excite",
                     "--duration", "0.2", "--log", str(tmp_path / "run.csv"), "-q"]) == 0


def test_cli_quiet_before_the_command_and_subcommand_hint(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("NO_COLOR", "1")
    monkeypatch.chdir(tmp_path)
    for argv in (["-q", "run"], ["--quiet", "run"], ["run", "-q"]):
        assert cli.main([*argv, "--robot", "so101", "--policy", "excite", "--duration", "0.1"]) == 0
        assert capsys.readouterr().err == "", argv
    with pytest.raises(SystemExit) as stop:
        cli.main(["run", "--robot", "so101", "--policy", "excite", "--nope"])
    assert stop.value.code == 2
    assert capsys.readouterr().err == "error: unrecognized arguments: --nope\nhint: see 'sim2servo run --help'\n"


def test_cli_help_and_output_conventions(tmp_path, monkeypatch, capsys):
    # --help is plain and stable with NO_COLOR and a fixed width
    monkeypatch.setenv("NO_COLOR", "1")
    monkeypatch.setenv("COLUMNS", "100")
    with pytest.raises(SystemExit) as stop:
        cli.main(["--help"])
    assert stop.value.code == 0
    text = capsys.readouterr().out
    assert text.startswith("usage: sim2servo [-h] [--version] [-q] COMMAND ...\n\nRun policies on servo robots or MuJoCo")
    assert "examples:\n  sim2servo run --robot so101 --policy examples/beam/beam.onnx --duration 10" in text
    assert "\x1b[" not in text
    with pytest.raises(SystemExit):
        cli.main(["run", "--help"])
    text = capsys.readouterr().out
    assert "\nrobot:\n  --robot ROBOT" in text and "\nloop:\n" in text and "\noutput:\n  --log LOG" in text
    # a usage error: one error line and a hint, exit 2, no traceback
    with pytest.raises(SystemExit) as stop:
        cli.main(["probe"])
    err = capsys.readouterr().err
    assert stop.value.code == 2 and err == ("error: the following arguments are required: --robot\n"
                                           "hint: see 'sim2servo probe --help'\n"), err
    monkeypatch.chdir(tmp_path)
    assert cli.main(["export", "--from", "missing.toml", "--model", str(MODEL)]) == 2
    err = capsys.readouterr().err
    assert err.startswith("error: ") and "Traceback" not in err, err
    # results as aligned fields on stdout, the note on stderr
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "0.2"]) == 0
    out, err = capsys.readouterr()
    assert re.search(r"^  ticks     10\n  period    20.00 ms\n", out, re.M) and "\x1b[" not in out + err, out
    assert "note: no --port given" in err and err.startswith("sim2servo ")
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "0.2", "--quiet"]) == 0
    assert capsys.readouterr().err == ""
    # colour only when forced
    monkeypatch.delenv("NO_COLOR")
    monkeypatch.setenv("FORCE_COLOR", "1")
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "0.2"]) == 0
    assert "\x1b[36mnote:\x1b[0m" in capsys.readouterr().err


def test_run_rejects_a_zero_rate_and_a_negative_duration(tmp_path, monkeypatch, capsys):
    # hz=0 used to fall back to the YAML rate, and a negative duration ran 0 ticks with exit 0
    with pytest.raises(ValueError, match="rate_hz"):
        Robot("so101").run("excite", hz=0, duration=0.1)
    monkeypatch.chdir(tmp_path)
    assert cli.main(["run", "--robot", "so101", "--policy", "excite", "--duration", "-1", "-q"]) == 2
    assert capsys.readouterr().err.startswith("error: run_loop: duration_s")
    assert cli.main(["run", "--robot", "missing.yaml", "--policy", "excite", "-q"]) == 2
    assert capsys.readouterr().err == "error: no robot file missing.yaml\nhint: check the path\n"
    model = tmp_path / "cal.xml"
    sim2servo.export(VALUES, MODEL, model)
    assert cli.main(["run", "--robot", "so101", "--model", str(model), "--policy", "excite", "--duration", "0.1"]) == 0
    assert f"using the MuJoCo model {model}" in capsys.readouterr().err
