# Beam balancing

A simplified SO-101 holds a beam in the gripper; the policy tilts the wrist to keep a ball near the
center. Model: [robots/models/so101_beam.xml](../../robots/models/so101_beam.xml). Policy inputs and
outputs: the `policy` section of [robots/so101.yaml](../../robots/so101.yaml).

```bash
python examples/beam/train.py          # about 5 s on a laptop, writes beam.onnx
sim2servo run --robot so101 --policy examples/beam/beam.onnx --duration 10
```

## On the real-mesh SO-101 (the README demo)

[so101_scene.py](so101_scene.py) puts the beam and a rolling ball on the official SO-101 model
(`so101_new_calib.xml` from TheRobotStudio/SO-ARM100, meshes and actuator values unchanged).
[docs/make_demo.py](../../docs/make_demo.py) builds that scene, exports a calibrated copy from
ActuatorID's fitted values, trains one policy on each with `train.py` (seed 0), runs both on the
calibrated model through the sim2servo loop and renders `docs/beam_demo.gif`, `docs/beam_demo.mp4` and `docs/beam_results.png`:

```bash
pip install . pillow onnx numpy matplotlib      # and ffmpeg on the PATH
python docs/make_demo.py --so101 path/to/so101_new_calib.xml --values path/to/so101_tool_record.toml
```

Robot file: [so101_beam.yaml](so101_beam.yaml) (home pose with the gripper level). Policies:
`so101_stock.onnx`, `so101_calibrated.onnx`. Result from six ball starts (-11 to +11 cm), 15 s each:
the stock-trained policy keeps the ball 2 to 6 cm off centre and never settles (RMS 4.1 cm over the
last 5 s); the calibrated one holds it within 1.3 cm every time (RMS 0.9 cm). Neither drops the
ball. The calibrated values have far lower servo stiffness, more joint friction and the firmware's
acceleration ramp; a policy trained without them settles into an off-centre wobble. Scored on the stock
model instead, the result reverses (the calibrated-tuned controller drops the ball), and on models neither
was tuned on neither settles reliably. So this shows that the actuator values matter, not which one
transfers to the real arm; that is the v0.1 hardware test. Policies are 5-gain linear controllers tuned
by cross-entropy search.

To train with your own arm's values, fit them with ActuatorID, export them into a copy of the beam
model and train on that:

```bash
sim2servo calibrate --logs runs/ --out my_arm
sim2servo export --from my_arm.toml --to mujoco --model robots/models/so101_beam.xml --out so101_beam_cal.xml
python examples/beam/train.py --model so101_beam_cal.xml
```

Without an arm, `examples/so101_follower/follower.toml` (a published SO-101 follower fit) works in place of
`my_arm.toml`.

In the simplified model the ball slides on a joint instead of rolling, and the arm links are
gravity-compensated. On hardware the ball position needs a sensor (camera or distance sensor); that is part of v0.1.
