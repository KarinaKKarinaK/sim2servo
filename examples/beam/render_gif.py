"""Render the beam policy in MuJoCo to a GIF (the README demo).

    python examples/beam/render_gif.py [--out docs/beam.gif]

The ball starts off-center and gets a push at 3.5 s. Policy at 50 Hz, as in robots/so101.yaml.
Needs: pip install mujoco onnxruntime numpy, and ffmpeg on the PATH.
"""

import argparse
import subprocess
import tempfile
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[2]
HZ, FPS, DURATION, PUSH_AT = 50, 25, 7.0, 3.5
ACTION_SCALE, WRIST_LIMITS = 0.3, (-1.66, 1.66)  # robots/so101.yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default=ROOT / "robots/models/so101_beam.xml")
    parser.add_argument("--policy", default=Path(__file__).parent / "beam.onnx")
    parser.add_argument("--out", default=ROOT / "docs/beam.gif")
    args = parser.parse_args()

    m = mujoco.MjModel.from_xml_path(str(args.model))
    m.geom_rgba[m.geom("floor").id] = [0.12, 0.12, 0.14, 1]
    m.vis.headlight.ambient[:] = 0.35
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    session = ort.InferenceSession(str(args.policy), providers=["CPUExecutionProvider"])
    wrist, ball = m.joint("wrist_flex"), m.joint("ball")
    act = m.actuator("wrist_flex").id
    ball_pos, ball_vel = m.sensor("ball_pos").adr[0], m.sensor("ball_vel").adr[0]

    renderer = mujoco.Renderer(m, height=300, width=480)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = d.xpos[m.body("beam").id] + [0.0, 0.0, -0.06]
    cam.distance, cam.azimuth, cam.elevation = 0.75, 90.0, -12.0

    substeps = round(1.0 / HZ / m.opt.timestep)
    ticks_per_frame = HZ // FPS
    with tempfile.TemporaryDirectory() as tmp:
        for k in range(int(DURATION * HZ)):
            if k == int(PUSH_AT * HZ):
                d.qvel[ball.dofadr[0]] = 0.35
            obs = np.array([[d.sensordata[ball_pos], d.sensordata[ball_vel],
                             d.qpos[wrist.qposadr[0]], d.qvel[wrist.dofadr[0]]]], dtype=np.float32)
            action = session.run(None, {"obs": obs})[0][0, 0]
            d.ctrl[act] = np.clip(ACTION_SCALE * action, *WRIST_LIMITS)
            for _ in range(substeps):
                mujoco.mj_step(m, d)
            if k % ticks_per_frame == 0:
                renderer.update_scene(d, cam)
                frame = renderer.render()
                (Path(tmp) / f"{k // ticks_per_frame:04d}.rgb").write_bytes(frame.tobytes())
        frames = sorted(Path(tmp).glob("*.rgb"))
        raw = Path(tmp) / "all.rgb"
        raw.write_bytes(b"".join(f.read_bytes() for f in frames))
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", "480x300", "-r", str(FPS), "-i", str(raw), "-filter_complex",
             "split[a][b];[a]palettegen=max_colors=64[p];[b][p]paletteuse=dither=none",
             "-loop", "0", str(args.out)],
            check=True)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
