# Open Duck Mini v2 in simulation

Runs the pretrained Open Duck Mini v2 walking policy in MuJoCo through sim2servo's loop
(`MujocoBus` + `run_loop`) and checks that the duck walks forward for 10 s without falling.

## Upstream files and licenses

Nothing from upstream is committed here. `fetch.py` downloads, at pinned commits, into
`.cache/open_duck/` (gitignored):

| What | Repository | Commit | License |
|---|---|---|---|
| MuJoCo model (`playground/open_duck_mini_v2/xmls/`) | apirrone/Open_Duck_Playground | `b9be205ac64488c23504ca42e5ec790337adeec3` | none |
| Policy `BEST_WALK_ONNX_2.onnx` | apirrone/Open_Duck_Mini | `b23317a485b3cec7d8417f352478778b3475173c` | Apache-2.0 |

The Playground repository has no license file. The model is downloaded for your own local use;
respect the upstream author's terms and do not redistribute it. The observation layout below was
learned by reading upstream code, not copied.

## Run

```sh
python examples/open_duck/fetch.py      # needs network; writes .cache/open_duck/
cmake --build build
./build/examples/open_duck/open_duck_walk            # --seconds 10 --vx 0.15
./build/tests/sim2servo_tests "Open Duck*"           # walk test skips without the download
```

If Python cannot verify GitHub's certificate (python.org builds on macOS), run
`Install Certificates.command` or set `SSL_CERT_FILE=/etc/ssl/cert.pem`.

Result on macOS with MuJoCo 4.1.0 (from the mujoco wheel):

```
ticks 500, forward 0.898 m, sideways 0.077 m, min height 0.200 m, min up_z 0.997
PASS: walked forward without falling
```

## Policy inputs and outputs

From `mujoco_infer.py` (Playground) and `v2_rl_walk_mujoco.py` (Open_Duck_Mini_Runtime), 101 floats:

| Slice | Size | Source in sim2servo |
|---|---|---|
| gyro | 3 | MuJoCo `gyro` sensor at the `imu` site, `sensor:gyro[i]` |
| accelerometer | 3 | `accelerometer` sensor, plus 1.3 on x as in `mujoco_infer.py` |
| command | 7 | vx, vy, yaw rate, then neck pitch, head pitch, head yaw, head roll |
| joint position - home | 14 | `Reading::position` |
| joint velocity * 0.05 | 14 | `Reading::velocity` |
| last 3 actions | 42 | controller state, newest first |
| motor targets | 14 | controller state |
| feet contacts | 2 | `contact` sensors added by `sim2servo_scene.xml` |
| gait phase cos, sin | 2 | 27 steps per period (0.54 s at 50 fps, `polynomial_coefficients.pkl`) |

Output: 14 actions; `target = home + 0.25 * action`, limited to 5.24 rad/s, at 50 Hz.
Physics step 2 ms. Joint order is `robots/open_duck_mini_v2.yaml`.

## Known differences from upstream

- The training env (`joystick.py`) does not apply the 1.3 accelerometer offset (the JAX `.at[].set`
  result is discarded); `mujoco_infer.py` does. Both walk in this setup; the default follows
  `mujoco_infer.py`. Set `Options::accelerometer_x_bias = 0` to drop it.
- Upstream's first observation comes after one physics step; here it comes from the initial state.
- The generic `PolicyController` cannot build this observation (action history, phase, command),
  so `robots/open_duck_mini_v2.yaml` has no `policy` section and `sim2servo run` does not drive
  the duck. The hardware path also still needs a BNO055 IMU and foot switch reader.
