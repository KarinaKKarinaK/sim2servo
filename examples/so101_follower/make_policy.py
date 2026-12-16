"""Write wrist_swing.onnx: a relay that swings the SO-101 wrist between two goals.

    python examples/so101_follower/make_policy.py [--out wrist_swing.onnx] [--switch 0.15]

Inputs (so101_wrist.yaml): wrist_flex position and the last wrist_flex goal, in rad. Output: +1 or
-1, scaled by action_scale (0.2 rad) around home (0 rad). The goal flips once the wrist has moved past
+-switch toward it, so the swing period depends on the actuator: delay, stiffness and the firmware's
acceleration ramp. It needs no sensors beyond the servos, so the same file runs in sim and on the
arm, and the period and amplitude of the two logs can be compared. Assumes wrist_flex home is 0.

Needs: pip install onnx
"""

import argparse
from pathlib import Path

import onnx
from onnx import TensorProto, helper


def build(switch):
    def scalar(name, value, dtype=TensorProto.FLOAT):
        return helper.make_tensor(name, dtype, [], [value])

    nodes = [
        helper.make_node("Gather", ["obs", "i0"], ["p"], axis=1),            # wrist position
        helper.make_node("Gather", ["obs", "i1"], ["g"], axis=1),            # last goal
        helper.make_node("Add", ["g", "eps"], ["g_eps"]),                    # first tick: goal 0 -> +1
        helper.make_node("Sign", ["g_eps"], ["s"]),                          # direction of the goal
        helper.make_node("Mul", ["s", "p"], ["progress"]),
        helper.make_node("Greater", ["progress", "switch"], ["passed"]),
        helper.make_node("Cast", ["passed"], ["passed_f"], to=TensorProto.FLOAT),
        helper.make_node("Mul", ["passed_f", "two"], ["two_passed"]),
        helper.make_node("Sub", ["one", "two_passed"], ["keep"]),            # +1 keep, -1 flip
        helper.make_node("Mul", ["s", "keep"], ["a"]),
        helper.make_node("Reshape", ["a", "shape"], ["action"]),
    ]
    init = [scalar("i0", 0, TensorProto.INT64), scalar("i1", 1, TensorProto.INT64),
            scalar("eps", 1e-3), scalar("switch", switch), scalar("one", 1.0), scalar("two", 2.0),
            helper.make_tensor("shape", TensorProto.INT64, [2], [1, 1])]
    graph = helper.make_graph(
        nodes, "wrist_swing",
        [helper.make_tensor_value_info("obs", TensorProto.FLOAT, [1, 2])],
        [helper.make_tensor_value_info("action", TensorProto.FLOAT, [1, 1])],
        initializer=init)
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 13)])
    model.ir_version = 8
    onnx.checker.check_model(model)
    return model


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", default=Path(__file__).parent / "wrist_swing.onnx")
    parser.add_argument("--switch", type=float, default=0.15, help="flip point, rad from home")
    args = parser.parse_args()
    onnx.save(build(args.switch), str(args.out))
    print("wrote", args.out)


if __name__ == "__main__":
    main()
