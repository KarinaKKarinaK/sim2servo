# Beam balancing

A simplified SO-101 holds a beam in the gripper; the policy tilts the wrist to keep a ball near the
center. Model: [robots/models/so101_beam.xml](../../robots/models/so101_beam.xml). Policy inputs and
outputs: the `policy` section of [robots/so101.yaml](../../robots/so101.yaml).

```bash
python examples/beam/train.py          # about 5 s on a laptop, writes beam.onnx
sim2servo run --robot so101 --policy examples/beam/beam.onnx --duration 10
python examples/beam/render_gif.py     # the README GIF; needs onnxruntime and ffmpeg
```

To train with a measured delay, export it into a copy of the model and train on that:

```bash
sim2servo probe --robot so101 --port /dev/ttyACM0 --joint wrist_flex
sim2servo export --from probe.toml --to mujoco --out so101_beam_delay.xml
python examples/beam/train.py --model so101_beam_delay.xml
```

The ball slides on a joint instead of rolling, and the arm links are gravity-compensated. On
hardware the ball position needs a sensor (camera or distance sensor); that is part of v0.1.
