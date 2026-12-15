"""Python package tests. Everything runs on MujocoBus; no hardware needed."""

import csv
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


def test_run_writes_an_actuatorid_log(tmp_path):
    log = tmp_path / "run.csv"
    result = Robot("so101").run(POLICY, hz=50, duration=2.0, log=log)
    assert result.ticks == 100
    assert result.timing["overruns"] == 0
    with open(log) as f:
        header = next(csv.reader(f))
    assert header[:2] == ["t", "t_command"]
    assert "command_wrist_flex" in header and "angle_wrist_flex" in header


def test_probe_then_export(tmp_path):
    probe = Robot("so101", command_delay=0.03).probe(steps=2, hold=0.5, hz=250, out=tmp_path / "p.toml")
    assert 0.03 < probe.delay_mean < 0.05
    out = tmp_path / "model.xml"
    values = sim2servo.export(tmp_path / "p.toml", sim2servo.ROBOTS / "models/so101_beam.xml", out)
    model = mujoco.MjModel.from_xml_path(str(out))
    assert model.actuator_delay == pytest.approx([values["delay"]] * model.nu)


def test_cli(tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    assert cli.main(["probe", "--robot", "so101", "--steps", "2", "--hold", "0.5"]) == 0
    assert cli.main(["export", "--from", "probe.toml", "--to", "mujoco"]) == 0
    assert Path("so101_beam_delay.xml").exists()
    assert cli.main(["run", "--robot", "so101", "--policy", str(POLICY), "--duration", "1"]) == 0
    assert "50 ticks" in capsys.readouterr().out
    assert cli.main(["run", "--robot", "so101", "--policy", "missing.onnx"]) == 1
