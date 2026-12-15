"""Python package tests. Everything runs on MujocoBus; no hardware needed."""

import csv
import tomllib
from pathlib import Path

import mujoco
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
    assert cli.main(["export", "--from", "probe.toml", "--model", str(MODEL), "--out", "x.xml"]) == 1
    assert cli.main(["run", "--robot", "so101", "--model", "cal.xml", "--policy", str(POLICY),
                     "--duration", "1"]) == 0
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "1"]) == 0
    assert "50 ticks" in capsys.readouterr().out
    assert cli.main(["run", "--robot", "so101", "--policy", "missing.onnx"]) == 1
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "0.2",
                     "--realtime"]) == 0
    assert "ticks, period" in capsys.readouterr().out  # wall-clock paced: overruns vary


def test_calibrate_without_actuatorid(tmp_path, monkeypatch, capsys):
    import importlib.util
    real = importlib.util.find_spec
    monkeypatch.setattr(importlib.util, "find_spec", lambda name, *a: None if name == "actuatorid" else real(name, *a))
    for i in range(2):
        Robot("so101").run(POLICY, hz=50, duration=0.5, log=tmp_path / f"run{i}.csv")
    assert cli.main(["calibrate", "--logs", str(tmp_path)]) == 1
    assert "pip install actuatorid" in capsys.readouterr().err
    assert cli.main(["calibrate", "--logs", str(tmp_path / "empty")]) == 1
