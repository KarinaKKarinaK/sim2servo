"""Beam balancing scene on the official SO-101 MuJoCo model (real meshes and actuator values).

    python examples/beam/so101_scene.py path/to/so101_new_calib.xml out.xml

Takes so101_new_calib.xml from TheRobotStudio/SO-ARM100 (Simulation/SO101) unchanged and adds a
beam held in the gripper, end stops and a ball that rolls along the beam. The ball is a slide joint
plus a spin joint tied to it by an equality (spin = x / r), so it rolls without slipping and has
the rolling inertia of a solid sphere. The arm keeps gravity and the official actuator values
(the "stock" model); `sim2servo export` writes the calibrated copy. Home pose in so101_beam.yaml.
"""

import argparse
from pathlib import Path

import mujoco
import numpy as np

HOME = [0.0, -1.0, 1.0, 0.0, 0.0, 0.0]  # joints in so101_beam.yaml; the gripper is level here
BEAM_HALF, BEAM_OFFSET = 0.15, 0.13  # metres; the beam centre sits this far ahead of the jaws
BALL_R, CAP = 0.015, 0.006
BALL_RANGE = BEAM_HALF - CAP - BALL_R


def build(official_xml, out_xml, ball0=0.08, ball_v0=0.0):
    official_xml = Path(official_xml).resolve()
    spec = mujoco.MjSpec.from_file(str(official_xml))
    spec.meshdir = str((official_xml.parent / (spec.meshdir or ".")).resolve())
    spec.modelname = "so101_beam_real"
    frame = next(s for s in spec.sites if s.name == "gripperframe")
    gripper = spec.body("gripper")
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, np.asarray(frame.quat, float))
    centre = np.asarray(frame.pos) + rot.reshape(3, 3) @ [BEAM_OFFSET, 0.0, 0.0]
    beam = gripper.add_body(name="beam", pos=centre, quat=frame.quat)
    plain = dict(contype=0, conaffinity=0, group=2)
    beam.add_geom(name="beam", type=mujoco.mjtGeom.mjGEOM_BOX, size=[BEAM_HALF, 0.018, 0.003],
                  mass=0.03, rgba=[0.75, 0.77, 0.80, 1], **plain)
    for side in (-1, 1):
        beam.add_geom(name=f"stop{side:+d}", type=mujoco.mjtGeom.mjGEOM_BOX,
                      pos=[side * (BEAM_HALF - CAP / 2), 0, 0.012], size=[CAP / 2, 0.018, 0.009],
                      mass=0.002, rgba=[0.75, 0.77, 0.80, 1], **plain)
    ball = beam.add_body(name="ball", pos=[0, 0, 0.003 + BALL_R])
    ball.add_joint(name="ball", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0],
                   range=[-BALL_RANGE, BALL_RANGE], damping=0.0005, armature=0, frictionloss=0)
    ball.add_joint(name="ball_spin", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0],
                   damping=0, armature=0, frictionloss=0)
    ball.add_geom(name="ball", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[BALL_R, 0, 0], mass=0.01,
                  rgba=[0.9, 0.9, 0.92, 1], **plain)
    spec.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, name1="ball_spin", name2="ball",
                      data=[0, 1 / BALL_R, 0, 0, 0] + [0] * 7, objtype=mujoco.mjtObj.mjOBJ_JOINT)
    spec.add_sensor(name="ball_pos", type=mujoco.mjtSensor.mjSENS_JOINTPOS,
                    objtype=mujoco.mjtObj.mjOBJ_JOINT, objname="ball")
    spec.add_sensor(name="ball_vel", type=mujoco.mjtSensor.mjSENS_JOINTVEL,
                    objtype=mujoco.mjtObj.mjOBJ_JOINT, objname="ball")
    spec.add_key(name="home", qpos=HOME + [ball0, ball0 / BALL_R],
                 qvel=[0.0] * 6 + [ball_v0, ball_v0 / BALL_R])
    spec.compile()
    Path(out_xml).parent.mkdir(parents=True, exist_ok=True)
    Path(out_xml).write_text(spec.to_xml())
    return Path(out_xml)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("official_xml")
    parser.add_argument("out_xml")
    args = parser.parse_args()
    print("wrote", build(args.official_xml, args.out_xml))
