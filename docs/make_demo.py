"""README demo (docs/beam.gif, docs/beam.mp4): beam balancing on the real-mesh SO-101, two policies.

    python docs/make_demo.py [--so101 path/to/so101_new_calib.xml] [--values my_arm.toml] [--skip-train]

1. Builds the beam scene on the official SO-101 model (examples/beam/so101_scene.py, "stock") and
   its calibrated copy with `sim2servo.export` from ActuatorID's fitted values.
2. Trains one policy on each with examples/beam/train.py, same code, same seed
   (examples/beam/so101_stock.onnx, examples/beam/so101_calibrated.onnx).
3. Runs both on the calibrated model through sim2servo's own loop (C++ MujocoBus via the Python
   bindings), from six ball starts, and prints how well each keeps the ball centred.
4. Renders one run per policy from the loop's log (joint angles, ball sensor, tick timestamps, CSV);
   the render model only adds lights and materials and is posed from the logged values.

Needs: pip install . pillow onnx numpy, and ffmpeg on the PATH. The ActuatorID values default to
../ActuatorID.jl/hardware/results/so101_tool_record.toml; the model to ../models/SO-ARM100.
"""

import argparse
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import sim2servo

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "examples/beam"))
import so101_scene  # noqa: E402
import train  # noqa: E402

OUT = ROOT / "build/demo"
YAML = ROOT / "examples/beam/so101_beam.yaml"
HZ, FPS, SECONDS, BALL0, SEED = 50, 25, 13.0, 0.08, 0
STARTS = (-0.11, -0.08, -0.05, 0.05, 0.08, 0.11)
SETTLED = 0.02  # metres: "centred" means |x| stays below this over the last 2 s
W, H, PW, PH, TOP = 1120, 640, 560, 300, 112
SS = 2
BG = (11, 11, 15)
TEXT, DIM, FAINT = (236, 237, 240), (140, 144, 152), (60, 62, 70)
PANELS = [("stock", "Policy trained on stock actuators", "official MuJoCo values of the SO-101",
           (0.88, 0.62, 0.16)),
          ("calibrated", "Policy trained on calibrated actuators (ActuatorID)",
           "fitted to logs of a real SO-101", (0.08, 0.70, 0.40))]
SERVO = (0.06, 0.06, 0.07)
ALU = (0.78, 0.80, 0.83)


def font(size, weight="Regular", mono=False):
    f = ImageFont.truetype(f"/System/Library/Fonts/{'SFNSMono' if mono else 'SFNS'}.ttf", size)
    f.set_variation_by_name(weight)
    return f


def rgb255(c):
    return tuple(int(255 * v) for v in c)


def scene(official, values, ball0, ball_v0=0.0, tag="run"):
    stock = so101_scene.build(official, OUT / f"{tag}_stock.xml", ball0, ball_v0)
    calibrated = OUT / f"{tag}_calibrated.xml"
    sim2servo.export(values, stock, calibrated)
    return stock, calibrated


def run(model, policy, seconds):
    """One run through sim2servo's loop. Returns the result and the path of its CSV log."""
    result = sim2servo.Robot(YAML, model=model).run(policy, hz=HZ, duration=seconds)
    csv = OUT / f"{Path(policy).stem}_on_calibrated.csv"
    result.write_csv(str(csv))
    return result, csv


def evaluate(official, values, policies):
    print("ball start  " + "  ".join(f"{x0 * 100:+5.0f} cm" for x0 in STARTS))
    for name, policy in policies.items():
        row, ok, rms = [], 0, []
        for x0 in STARTS:
            _, calibrated = scene(official, values, x0, tag="eval")
            result = sim2servo.Robot(YAML, model=calibrated).run(policy, hz=HZ, duration=15.0)
            x = np.array(result.sensors)[::2]
            dropped = np.abs(x).max() > so101_scene.BALL_RANGE - 0.002
            tail = np.abs(x[-2 * HZ:]).max()
            ok += (not dropped) and tail < SETTLED
            rms.append(np.sqrt(np.mean(x[-5 * HZ:] ** 2)))
            row.append(f"{'END' if dropped else '   '}{tail * 100:4.1f}")
        print(f"{name:11s} " + "  ".join(row) + f"   centred {ok}/{len(STARTS)}, "
              f"RMS last 5 s {np.mean(rms) * 100:.1f} cm")


def render_model(path):
    spec = mujoco.MjSpec.from_file(str(path))
    g = spec.visual.global_
    g.offwidth, g.offheight = PW * SS, PH * SS
    spec.visual.quality.offsamples = 8
    spec.visual.headlight.ambient = [0.16, 0.16, 0.17]
    spec.visual.headlight.diffuse = [0.72, 0.72, 0.72]
    spec.visual.headlight.specular = [0.7, 0.7, 0.7]
    bg = [c / 255 for c in BG]
    spec.visual.rgba.haze = [*bg, 1]
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=bg, rgb2=bg, width=64, height=64)
    for name, _, _, rgb in PANELS:
        spec.add_material(name=name, rgba=[*rgb, 1], specular=1.0, shininess=0.55, reflectance=0.25)
    spec.add_material(name="servo", rgba=[*SERVO, 1], specular=0.08, shininess=0.1)
    spec.add_material(name="alu", rgba=[*ALU, 1], specular=1.0, shininess=0.7, reflectance=0.2)
    spec.add_texture(name="ball", type=mujoco.mjtTexture.mjTEXTURE_CUBE,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, rgb1=[0.95, 0.95, 0.96],
                     rgb2=[0.25, 0.26, 0.29], width=64, height=64)
    ball = spec.add_material(name="ball", specular=0.6, shininess=0.6)
    ball.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "ball"
    spec.body("beam").add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.0015, 0.0185, 0.0032],
                               rgba=[0.2, 0.21, 0.24, 1], contype=0, conaffinity=0)  # centre mark
    model = spec.compile()
    arm = [i for i in range(model.ngeom) if model.geom_group[i] == 2 and model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH]
    servo = {i for i in arm if model.mesh(model.geom_dataid[i]).name.startswith("sts3215")}
    model.geom_matid[model.geom("ball").id] = model.material("ball").id
    model.geom_rgba[model.geom("ball").id] = 1
    for name in ("beam", "stop-1", "stop+1"):
        model.geom_matid[model.geom(name).id] = model.material("alu").id
        model.geom_rgba[model.geom(name).id] = (*ALU, 1)
    return model, arm, servo


def plot(draw, box, t, x, now, rgb, f_small):
    """Ball position against time, -15..15 cm, the last 10 s."""
    x0, y0, x1, y1 = box
    span, lim = 10.0, 0.15
    t_lo = max(0.0, now - span)
    mid = (y0 + y1) / 2
    draw.line([(x0, mid), (x1, mid)], fill=FAINT, width=1)
    for v in (-0.1, 0.1):
        y = mid - v / lim * (y1 - y0) / 2
        for xx in range(int(x0), int(x1), 8):
            draw.line([(xx, y), (xx + 3, y)], fill=FAINT)
        draw.text((x0 - 6, y), f"{v * 100:+.0f}", font=f_small, fill=DIM, anchor="rm")
    draw.text((x0 - 6, mid), "0", font=f_small, fill=DIM, anchor="rm")
    k = (t >= t_lo) & (t <= now)
    if k.sum() > 1:
        px = x0 + (t[k] - t_lo) / span * (x1 - x0)
        py = mid - np.clip(x[k], -lim, lim) / lim * (y1 - y0) / 2
        draw.line(list(zip(px, py)), fill=rgb255(rgb), width=2, joint="curve")
        draw.ellipse([px[-1] - 3, py[-1] - 3, px[-1] + 3, py[-1] + 3], fill=rgb255(rgb))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--so101", default=ROOT.parent / "models/SO-ARM100/Simulation/SO101/so101_new_calib.xml")
    parser.add_argument("--values", default=ROOT.parent / "ActuatorID.jl/hardware/results/so101_tool_record.toml")
    parser.add_argument("--skip-train", action="store_true", help="reuse the committed policies")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)

    stock_xml, cal_xml = scene(args.so101, args.values, BALL0)
    policies = {name: ROOT / f"examples/beam/so101_{name}.onnx" for name, *_ in PANELS}
    if not args.skip_train:
        for name, model in (("stock", stock_xml), ("calibrated", cal_xml)):
            print(f"training on the {name} model")
            w, b = train.cem(train.BeamEnv(model), 15, 32, elite=6, seed=SEED)
            train.export_onnx(w, b, policies[name])
    evaluate(args.so101, args.values, policies)

    runs = []
    for name, *_ in PANELS:
        result, csv = run(cal_xml, policies[name], SECONDS)
        q = np.array(result.position).reshape(-1, 6)
        ball = np.array(result.sensors).reshape(-1, 2)[:, 0]
        lines = csv.read_text().splitlines()
        runs.append(dict(t=np.array(result.t_read), q=q, x=ball, csv=lines, timing=result.timing))
        print(f"{name}: {result.ticks} ticks, period {result.timing['period_mean'] * 1000:.2f} ms, "
              f"RMS ball error {np.sqrt(np.mean(ball ** 2)) * 100:.1f} cm")

    model, arm, servo = render_model(cal_xml)
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, PH * SS, PW * SS)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.24, 0.0, 0.15]
    cam.distance, cam.azimuth, cam.elevation = 0.54, 118.0, -14.0
    renderer.update_scene(data, camera=cam)
    bg = tuple(int(v) for v in renderer.render()[2, 2])  # match the page to the rendered background
    spin = model.jnt_qposadr[model.joint("ball_spin").id]
    xadr = model.jnt_qposadr[model.joint("ball").id]
    materials = [model.material(p[0]).id for p in PANELS]
    servo_mat = model.material("servo").id

    f_title, f_head, f_sub = font(25, "Semibold"), font(19, "Semibold"), font(15)
    f_small, f_cap = font(13), font(14)
    f_mono, f_mono_b = font(13, mono=True), font(13, "Semibold", mono=True)
    header = runs[0]["csv"][0].split(",")
    cols = [header.index(c) for c in ("t", "command_wrist_flex", "angle_wrist_flex")]
    mp4 = ROOT / "docs/beam.mp4"
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
         "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "slow", "-pix_fmt", "yuv420p",
         "-crf", "20", "-movflags", "+faststart", str(mp4)], stdin=subprocess.PIPE)
    frames = int(SECONDS * FPS)
    for f in range(frames):
        tick = f * HZ // FPS
        canvas = Image.new("RGB", (W, H), bg)
        draw = ImageDraw.Draw(canvas)
        draw.text((W // 2, 22), "SO-101 balancing a ball, run through the sim2servo loop at 50 Hz",
                  font=f_title, fill=TEXT, anchor="mt")
        draw.line([(PW, TOP - 40), (PW, H - 50)], fill=FAINT)
        for i, ((name, label, sub, rgb), r) in enumerate(zip(PANELS, runs)):
            x0 = i * PW
            data.qpos[:6] = r["q"][tick]
            data.qpos[xadr] = r["x"][tick]
            data.qpos[spin] = r["x"][tick] / so101_scene.BALL_R
            mujoco.mj_kinematics(model, data)
            for g in arm:
                model.geom_matid[g] = servo_mat if g in servo else materials[i]
                model.geom_rgba[g] = (*SERVO, 1) if g in servo else (*rgb, 1)
            renderer.update_scene(data, camera=cam)
            img = Image.fromarray(renderer.render()).resize((PW, PH), Image.LANCZOS)
            canvas.paste(img, (x0, TOP))
            cx = x0 + PW // 2
            draw.text((cx, 64), label, font=f_head, fill=rgb255(rgb), anchor="mt")
            draw.text((cx, 89), sub, font=f_sub, fill=DIM, anchor="mt")
            t = r["t"]
            period = (t[tick] - t[tick - 1]) * 1000 if tick else r["timing"]["period_mean"] * 1000
            draw.text((x0 + 18, TOP + 8), f"tick {tick:4d}  t={t[tick]:.2f} s  period {period:4.1f} ms",
                      font=f_mono, fill=DIM)
            # ball position plot
            py0 = TOP + PH + 14
            draw.text((x0 + 44, py0), "ball position on the beam, cm", font=f_small, fill=DIM)
            rms = np.sqrt(np.mean(r["x"][:tick + 1] ** 2)) * 100
            draw.text((x0 + PW - 20, py0), f"now {r['x'][tick] * 100:+5.1f}   RMS {rms:4.1f}",
                      font=f_mono, fill=TEXT, anchor="ra")
            plot(draw, (x0 + 44, py0 + 20, x0 + PW - 20, py0 + 92), t, r["x"], t[tick], rgb, f_small)
            # streaming CSV, three of its columns
            cy = py0 + 104
            draw.text((x0 + 44, cy), "CSV log   t, command_wrist_flex, angle_wrist_flex",
                      font=f_mono_b, fill=DIM)
            for j, k in enumerate(range(max(0, tick - 2), tick + 1)):
                row = r["csv"][k + 1].split(",")
                text = ", ".join(f"{float(row[c]):9.5f}" for c in cols)
                draw.text((x0 + 44, cy + 18 + 16 * j), text, font=f_mono,
                          fill=TEXT if k == tick else DIM)
        draw.text((W // 2, H - 30), "Both run on the calibrated model, which stands in for the real arm "
                                    "until the v0.1 hardware run. Same training code and seed.",
                  font=f_cap, fill=DIM, anchor="mt")
        ffmpeg.stdin.write(canvas.tobytes())
        if f == frames // 2:
            canvas.save(OUT / "middle_frame.png")
    ffmpeg.stdin.close()
    ffmpeg.wait()
    gif = ROOT / "docs/beam.gif"
    subprocess.run(
        ["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp4), "-vf",
         "fps=15,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];"
         "[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
         "-loop", "0", str(gif)], check=True)
    for p in (mp4, gif):
        print(f"wrote {p} ({p.stat().st_size / 1e6:.2f} MB)")
    print(f"middle frame: {OUT / 'middle_frame.png'}")


if __name__ == "__main__":
    main()
