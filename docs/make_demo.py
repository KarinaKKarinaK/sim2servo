"""README demo: beam balancing on the real-mesh SO-101 with two policies.

    python docs/make_demo.py [--so101 path/to/so101_new_calib.xml] [--values my_arm.toml] [--skip-train]

Writes docs/beam_demo.gif, docs/beam_demo.mp4 (the two runs side by side) and docs/beam_results.png (ball
position against time and the six-start summary).

1. Builds the beam scene on the official SO-101 model (examples/beam/so101_scene.py, "stock") and
   its calibrated copy with `sim2servo.export` from ActuatorID's fitted values.
2. Trains one policy on each with examples/beam/train.py, same code, same seed
   (examples/beam/so101_stock.onnx, examples/beam/so101_calibrated.onnx).
3. Runs both on the calibrated model through sim2servo's own loop (C++ MujocoBus via the Python
   bindings), from six ball starts, and reports how well each keeps the ball centred.
4. Renders one run per policy from the loop's log (joint angles and ball sensor per tick). The
   render model only adds a floor, skybox and light and is posed from the logged values.

Needs: pip install . pillow onnx numpy matplotlib, and ffmpeg on the PATH. The ActuatorID values
default to ../ActuatorID.jl/hardware/results/so101_tool_record.toml; the model to ../models/SO-ARM100.
"""

import argparse
import subprocess
import sys
from pathlib import Path

import matplotlib
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import sim2servo

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "examples/beam"))
import so101_scene  # noqa: E402
import train  # noqa: E402

OUT = ROOT / "build/demo"
YAML = ROOT / "examples/beam/so101_beam.yaml"
HZ, FPS, SECONDS, BALL0, SEED = 50, 25, 13.0, 0.08, 0
STARTS = (-0.11, -0.08, -0.05, 0.05, 0.08, 0.11)
SETTLED = 0.02  # metres: "centred" means |x| stays below this over the last 2 s
PW, PH, SS = 540, 420, 2  # panel size; render at SS x and downsample
POLICIES = {"stock": "stock actuators", "calibrated": "ActuatorID actuators"}


def scene(official, values, ball0, tag):
    stock = so101_scene.build(official, OUT / f"{tag}_stock.xml", ball0)
    calibrated = OUT / f"{tag}_calibrated.xml"
    sim2servo.export(values, stock, calibrated)
    return stock, calibrated


def ball_track(model, policy, seconds):
    """One run through sim2servo's loop: tick times, joint angles, ball position."""
    result = sim2servo.Robot(YAML, model=model).run(policy, hz=HZ, duration=seconds)
    result.write_csv(str(OUT / f"{Path(policy).stem}_on_calibrated.csv"))
    q = np.array(result.position).reshape(-1, 6)
    return np.array(result.t_read), q, np.array(result.sensors).reshape(-1, 2)[:, 0]


def evaluate(official, values, policies):
    """Per policy: settled count and per-start RMS ball error over the last 5 s."""
    summary = {}
    for name, policy in policies.items():
        settled, rms = 0, []
        for x0 in STARTS:
            _, calibrated = scene(official, values, x0, "eval")
            _, _, x = ball_track(calibrated, policy, 15.0)
            dropped = np.abs(x).max() > so101_scene.BALL_RANGE - 0.002
            settled += (not dropped) and np.abs(x[-2 * HZ:]).max() < SETTLED
            rms.append(np.sqrt(np.mean(x[-5 * HZ:] ** 2)))
        summary[name] = (settled, np.array(rms))
        print(f"{name:11s} settled {settled}/{len(STARTS)}, RMS last 5 s per start (cm) "
              f"{np.round(np.array(rms) * 100, 1)}, mean {np.mean(rms) * 100:.1f}")
    return summary


def render_model(path):
    """The calibrated scene with MuJoCo's usual floor, skybox and light (as in Menagerie scenes)."""
    spec = mujoco.MjSpec.from_file(str(path))
    g = spec.visual.global_
    g.offwidth, g.offheight = PW * SS, PH * SS
    spec.visual.quality.offsamples = 8
    spec.visual.quality.shadowsize = 8192
    spec.visual.headlight.diffuse = [0.6, 0.6, 0.6]
    spec.visual.headlight.ambient = [0.3, 0.3, 0.3]
    spec.visual.headlight.specular = [0, 0, 0]
    spec.visual.rgba.haze = [0.15, 0.25, 0.35, 1]
    spec.add_texture(name="skybox", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT, rgb1=[0.3, 0.5, 0.7],
                     rgb2=[0, 0, 0], width=512, height=3072)
    spec.add_texture(name="groundplane", type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, mark=mujoco.mjtMark.mjMARK_EDGE,
                     rgb1=[0.2, 0.3, 0.4], rgb2=[0.1, 0.2, 0.3], markrgb=[0.8, 0.8, 0.8],
                     width=300, height=300)
    floor = spec.add_material(name="groundplane", texuniform=True, texrepeat=[5, 5], reflectance=0.2)
    floor.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "groundplane"
    spec.worldbody.add_light(pos=[0, 0, 1.5], dir=[0, 0, -1], castshadow=True,
                             type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                            material="groundplane", contype=0, conaffinity=0)
    return spec.compile()


def label_box(img, lines, font):
    """Text on a translucent dark box in the top-left corner, like the MuJoCo viewer's overlays."""
    overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    pad, step = 7, font.size + 4
    width = max(draw.textlength(s, font=font) for s in lines)
    draw.rectangle([8, 8, 8 + width + 2 * pad, 8 + len(lines) * step + 2 * pad - 4], fill=(0, 0, 0, 140))
    for i, s in enumerate(lines):
        draw.text((8 + pad, 8 + pad + i * step), s, font=font, fill=(255, 255, 255, 235))
    return Image.alpha_composite(img.convert("RGBA"), overlay).convert("RGB")


def figure(runs, summary, path):
    plt.rcParams.update({"font.size": 9, "axes.linewidth": 0.8, "lines.linewidth": 1.2})
    fig, (a, b) = plt.subplots(1, 2, figsize=(9, 3.2), gridspec_kw={"width_ratios": [1.6, 1]})
    for name, (t, _, x) in runs.items():
        a.plot(t, x * 100, label=f"trained on {POLICIES[name]}")
    a.axhspan(-SETTLED * 100, SETTLED * 100, color="0.9", lw=0, label="within 2 cm")
    a.axhline(0, color="0.5", lw=0.6)
    a.set(xlabel="time (s)", ylabel="ball position (cm)", xlim=(0, SECONDS),
          title=f"Ball released at {BALL0 * 100:.0f} cm, both on the calibrated model")
    a.legend(frameon=False, loc="upper right")
    width = 0.38
    for i, (name, (settled, rms)) in enumerate(summary.items()):
        b.bar(np.arange(len(STARTS)) + (i - 0.5) * width, rms * 100, width,
              label=f"{POLICIES[name]}: settled {settled}/{len(STARTS)}, mean {rms.mean() * 100:.1f} cm")
    b.set_xticks(range(len(STARTS)), [f"{x * 100:+.0f}" for x in STARTS])
    b.set(xlabel="ball start (cm)", ylabel="RMS ball error, last 5 s (cm)",
          title="Six starts, 15 s each")
    b.legend(frameon=False, loc="upper left", fontsize=8)
    b.set_ylim(0, max(r.max() for _, r in summary.values()) * 100 * 1.45)
    for ax in (a, b):
        ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--so101", default=ROOT.parent / "models/SO-ARM100/Simulation/SO101/so101_new_calib.xml")
    parser.add_argument("--values", default=ROOT.parent / "ActuatorID.jl/hardware/results/so101_tool_record.toml")
    parser.add_argument("--skip-train", action="store_true", help="reuse the committed policies")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)

    stock_xml, cal_xml = scene(args.so101, args.values, BALL0, "run")
    policies = {name: ROOT / f"examples/beam/so101_{name}.onnx" for name in POLICIES}
    if not args.skip_train:
        for name, model in (("stock", stock_xml), ("calibrated", cal_xml)):
            print(f"training on the {name} model")
            w, b = train.cem(train.BeamEnv(model), 15, 32, elite=6, seed=SEED)
            train.export_onnx(w, b, policies[name])
    summary = evaluate(args.so101, args.values, policies)
    runs = {name: ball_track(cal_xml, policies[name], SECONDS) for name in POLICIES}
    figure(runs, summary, ROOT / "docs/beam_results.png")

    model = render_model(cal_xml)
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, PH * SS, PW * SS)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.30, 0.0, 0.17]
    cam.distance, cam.azimuth, cam.elevation = 0.70, 118.0, -18.0
    spin = model.jnt_qposadr[model.joint("ball_spin").id]
    xadr = model.jnt_qposadr[model.joint("ball").id]
    font = ImageFont.truetype("/System/Library/Fonts/SFNSMono.ttf", 13)

    mp4 = ROOT / "docs/beam_demo.mp4"
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{2 * PW}x{PH}",
         "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "slow", "-pix_fmt", "yuv420p",
         "-crf", "20", "-movflags", "+faststart", str(mp4)], stdin=subprocess.PIPE)
    frames = int(SECONDS * FPS)
    for f in range(frames):
        tick = f * HZ // FPS
        canvas = Image.new("RGB", (2 * PW, PH))
        for i, (name, (t, q, x)) in enumerate(runs.items()):
            data.qpos[:6] = q[tick]
            data.qpos[xadr] = x[tick]
            data.qpos[spin] = x[tick] / so101_scene.BALL_R
            mujoco.mj_kinematics(model, data)
            renderer.update_scene(data, camera=cam)
            img = Image.fromarray(renderer.render()).resize((PW, PH), Image.LANCZOS)
            canvas.paste(label_box(img, [POLICIES[name], f"time {t[tick]:5.2f} s"], font), (i * PW, 0))
        ImageDraw.Draw(canvas).line([(PW, 0), (PW, PH)], fill=(0, 0, 0), width=2)
        ffmpeg.stdin.write(canvas.tobytes())
        if f == frames // 2:
            canvas.save(OUT / "middle_frame.png")
    ffmpeg.stdin.close()
    ffmpeg.wait()
    gif = ROOT / "docs/beam_demo.gif"
    subprocess.run(
        ["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp4), "-vf",
         "fps=15,split[a][b];[a]palettegen=max_colors=192:stats_mode=diff[p];"
         "[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
         "-loop", "0", str(gif)], check=True)
    for p in (mp4, gif, ROOT / "docs/beam_results.png"):
        print(f"wrote {p} ({p.stat().st_size / 1e6:.2f} MB)")
    print(f"middle frame: {OUT / 'middle_frame.png'}")


if __name__ == "__main__":
    main()
