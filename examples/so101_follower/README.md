# SO-101 follower: ActuatorID values to a policy run

A policy that needs only the servos, so the same command runs in sim and on the arm.

| File | What |
|---|---|
| [follower.toml](follower.toml) | ActuatorID 0.16 fit of one SO-101 follower (2026-12-15), including `acceleration = 40`, the firmware ramp in rad/s^2 |
| [so101_wrist.yaml](so101_wrist.yaml) | Robot config: wrist_flex position and last goal in, wrist_flex goal out, `action_scale: 0.2` |
| [wrist_swing.onnx](wrist_swing.onnx) | Relay policy: goal +-0.2 rad, flips when the wrist passes +-0.15 rad. Written by [make_policy.py](make_policy.py) |

The swing period depends on the actuator, so it is a quick sim-to-real check: on the model calibrated
from `follower.toml` the goal flips 41 times in 10 s, on the stock model 111 times. `sim2servo export`
stores the acceleration limit in the model and `MujocoBus` ramps each command at that limit every
physics step, as the Feetech firmware does (the same algorithm as ActuatorID's `FirmwareRamp`).

```bash
sim2servo export --from examples/so101_follower/follower.toml --to mujoco \
    --model robots/models/so101_beam.xml --out so101_cal.xml
sim2servo run --robot examples/so101_follower/so101_wrist.yaml --model so101_cal.xml \
    --policy examples/so101_follower/wrist_swing.onnx --duration 10 --log sim.csv
```

Use your own fit (`my_arm.toml`) for your arm. Before `--port`, set the offsets in
`so101_wrist.yaml` to your arm's calibration. This policy has not been run on hardware yet.
