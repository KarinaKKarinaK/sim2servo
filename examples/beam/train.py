"""Train the beam balancing policy in MuJoCo and export it to ONNX.

    python examples/beam/train.py [--model robots/models/so101_beam.xml] [--out beam.onnx]

The policy is linear, action = clip(W @ obs + b, -1, 1). The cross-entropy method refines a
PD guess from the textbook beam model x'' = g * tilt (stable gains are a narrow band at 50 Hz).
The observation and action match the policy section of robots/so101.yaml:
obs = [ball_pos, ball_vel, wrist_flex position, wrist_flex velocity], one action for wrist_flex,
goal = home + 0.3 * action. If the model holds a sim2servo_delay_range (written by
`sim2servo export`), each episode draws an actuator delay from it.

Needs: pip install mujoco numpy onnx
"""

import argparse
from pathlib import Path

import mujoco
import numpy as np
import onnx
from onnx import TensorProto, helper

ROOT = Path(__file__).resolve().parents[2]
HZ = 50.0            # rate_hz in robots/so101.yaml
ACTION_SCALE = 0.3   # policy.action_scale in robots/so101.yaml
EPISODE_S = 6.0
BALL_LIMIT = 0.13    # metres; the beam ends are at 0.14


class BeamEnv:
    def __init__(self, model_path):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.key = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home")
        self.ball_qadr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "ball")]
        wrist = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "wrist_flex")
        self.wrist_qadr = m.jnt_qposadr[wrist]
        self.wrist_dadr = m.jnt_dofadr[wrist]
        self.wrist_range = m.jnt_range[wrist]
        self.wrist_act = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "wrist_flex")
        self.pos_adr = m.sensor_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, "ball_pos")]
        self.vel_adr = m.sensor_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, "ball_vel")]
        self.substeps = round(1.0 / (HZ * m.opt.timestep))
        numeric = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, "sim2servo_delay_range")
        self.delay_range = None
        if numeric >= 0:
            adr = m.numeric_adr[numeric]
            self.delay_range = m.numeric_data[adr:adr + 2].copy()

    def rollout(self, w, b, ball0, rng):
        m, d = self.model, self.data
        if self.delay_range is not None:
            m.actuator_delay[:] = rng.uniform(*self.delay_range)
        mujoco.mj_resetDataKeyframe(m, d, self.key)
        d.qpos[:self.ball_qadr] = 0.0      # arm at the YAML home pose (all zeros)
        d.ctrl[:] = 0.0
        d.qpos[self.ball_qadr] = ball0
        mujoco.mj_forward(m, d)
        steps = int(EPISODE_S * HZ)
        cost = 0.0
        for k in range(steps):
            obs = np.array([d.sensordata[self.pos_adr], d.sensordata[self.vel_adr],
                            d.qpos[self.wrist_qadr], d.qvel[self.wrist_dadr]])
            action = float(np.clip(w @ obs + b, -1.0, 1.0))
            d.ctrl[self.wrist_act] = np.clip(ACTION_SCALE * action, *self.wrist_range)
            for _ in range(self.substeps):
                mujoco.mj_step(m, d)
            x, v = d.qpos[self.ball_qadr], d.qvel[self.ball_qadr]
            cost += x * x + 0.1 * v * v + 0.001 * action * action
            if abs(x) > BALL_LIMIT:
                return cost + 1.0 * (steps - k)
        return cost


def cem(env, iterations, population, elite, seed):
    rng = np.random.default_rng(seed)
    omega, zeta, g = 2.0, 0.7, 9.81   # PD guess: closed-loop frequency (rad/s) and damping
    mean = np.array([-omega**2, -2 * zeta * omega, 0.0, 0.0, 0.0]) / np.array([g * ACTION_SCALE] * 4 + [1])
    std = np.full(5, 0.3)
    starts = (-0.1, 0.06, 0.1)
    for it in range(iterations):
        samples = mean + std * rng.standard_normal((population, 5))
        costs = np.array([sum(env.rollout(s[:4], s[4], x0, rng) for x0 in starts) for s in samples])
        best = samples[np.argsort(costs)[:elite]]
        mean, std = best.mean(axis=0), best.std(axis=0) + 0.01
        print(f"iteration {it:2d}  best cost {costs.min():8.3f}  mean cost {costs.mean():8.3f}")
    return mean[:4], mean[4]


def export_onnx(w, b, path):
    weight = helper.make_tensor("W", TensorProto.FLOAT, [4, 1], w.astype(np.float32).tolist())
    bias = helper.make_tensor("b", TensorProto.FLOAT, [1], [float(b)])
    lo = helper.make_tensor("lo", TensorProto.FLOAT, [], [-1.0])
    hi = helper.make_tensor("hi", TensorProto.FLOAT, [], [1.0])
    graph = helper.make_graph(
        [helper.make_node("MatMul", ["obs", "W"], ["y"]),
         helper.make_node("Add", ["y", "b"], ["z"]),
         helper.make_node("Clip", ["z", "lo", "hi"], ["action"])],
        "beam_policy",
        [helper.make_tensor_value_info("obs", TensorProto.FLOAT, [1, 4])],
        [helper.make_tensor_value_info("action", TensorProto.FLOAT, [1, 1])],
        initializer=[weight, bias, lo, hi])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 13)])
    model.ir_version = 8
    onnx.checker.check_model(model)
    onnx.save(model, str(path))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--model", default=ROOT / "robots/models/so101_beam.xml")
    parser.add_argument("--out", default=Path(__file__).parent / "beam.onnx")
    parser.add_argument("--iterations", type=int, default=15)
    parser.add_argument("--population", type=int, default=32)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    env = BeamEnv(args.model)
    w, b = cem(env, args.iterations, args.population, elite=6, seed=args.seed)
    print("W =", np.round(w, 4), " b =", round(float(b), 4))
    export_onnx(w, b, args.out)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
