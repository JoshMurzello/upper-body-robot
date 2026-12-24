# From one demonstration to a checked path

[Controller](pi.md) · [HTTP API](api.md) · [Expected results](validation.md) · [Safety](safety.md)

Each trial stands on its own. The software records manual jogging, keeps marked events, simplifies the path and resamples it in joint space. The replay client reads one file. There is no training step or cross-trial averaging. The cameras capture context for later review. They do not correct the motion.

## 1. Check the supplied examples offline

Run commands from the project root in a POSIX shell. The simulation environment was captured on macOS with Python 3.12.14. The two NumPy pins for simulation and recording differ. Use separate environments.

```sh
python3.12 -m venv .venv-sim
.venv-sim/bin/python -m pip install -r Software-Firmware/mac/simulation/requirements.txt
SIM=.venv-sim/bin/python
REPLAY=Software-Firmware/mac/simulation/twin/replay_trial.py
DEMO=Software-Firmware/sample_data/trials/red_screwdriver
"$SIM" "$REPLAY" "$DEMO/20261224-020006" --dry-run
"$SIM" "$REPLAY" "$DEMO/20261224-021304" --dry-run
```

Each file lists the device order, times in seconds, three RS02 angles and four named servo angles in degrees. Replay checks the order, increasing timestamps, finite values, profile bounds and the model's joint range. It evaluates both shelf gaps on every frame at three J2 offsets. The default minimum is 15 mm for this experiment. This threshold has no general safety meaning. A useful negative test is to request `--min-clearance-mm 30` on the first sample. It should reject the 28.27 mm result.

## 2. Test an approach in simulation

Start the [local simulator](pi.md) in another terminal. Confirm the page shows SIM. In the original shell run the read-only checks below. The first prints one state observation. The second checks 21 positions along the approach from the controller pose to frame zero. Offline mode without `--check-start` skips this approach.

```sh
"$SIM" Software-Firmware/mac/simulation/twin/arm_jog_link.py --once
"$SIM" "$REPLAY" "$DEMO/20261224-020006" --check-start
```

The [workstation environment template](../../Software-Firmware/.env.example) uses loopback. For custom settings, run `cp -n Software-Firmware/.env.example .env` from the repository root, review the values, then run `. ./.env` at the repository root. Only source files you trust. The scripts read environment variables at startup. `--url` overrides `ARM_URL`. `ARM_CONFIG` selects the workstation profile. `ARM_REGISTRATION` selects the scene registration. Neither variable changes the Pi's files.

## 3. Record a practice demonstration

The original vision environment used Python 3.9.6. Python with a working desktop OpenCV window is required even when both cameras are disabled. Start with the simulated panel. Run these commands in a new shell at the repository root.

```sh
python3.9 -m venv .venv-vision
.venv-vision/bin/python -m pip install -r Software-Firmware/mac/vision/requirements.txt
VISION=.venv-vision/bin/python
"$VISION" Software-Firmware/mac/vision/record_trial.py --object practice --target tray --no-kinect --logitech-index -1
```

Click the **recorder** window before pressing a marker key. Switch to the jog panel to move simulated joints, then switch back to label the next sample.

| Recorder key | Meaning |
|---|---|
| Space | Start a new take from standby |
| C | Keep this checkpoint |
| G / R | Mark grasp or release and add a stop during smoothing |
| S / F | Finish as success or failure and return to standby |
| Q | Abort an open take and quit |

Only one marker is pending at a time. Wait for the printed marker confirmation. The recorder requests 10 Hz. The controller polls at 5 Hz in the reference configuration and the recorded effective rate was about 3 Hz. Images and joint samples share a row and sequence number. They are not hardware synchronized. Check timing gaps, repeated states, missing frames and the outcome yourself.

For a Logitech C920 use `--logitech-index 0` or the camera's actual OpenCV index. Allow camera access for the terminal application. For a Kinect v1 install `brew install libfreenect`, attach its powered USB adapter and omit `--no-kinect`. The wrapper loads the native library through ctypes. It records RGB and aligned depth in millimeters. Check startup warnings and output files if a camera is unavailable.

The default output is `trials/<object>/<timestamp>/` with `meta.json`, `states.jsonl` and optional `logitech/`, `kinect_rgb/` and `kinect_depth/` images. This folder is ignored by Git. Keep private captures and local hostnames out of shared archives.

## 4. Smooth one take

Set `TAKE` to the actual folder just recorded. The smoother writes or replaces `trajectory_smooth.json` in that folder. It needs at least three connected samples. Confirm the take is complete, continuous, correctly labeled and suitable for review. The smoother does not decide if a grasp worked.

```sh
TAKE=trials/practice/REPLACE_WITH_TIMESTAMP
.venv-vision/bin/python Software-Firmware/mac/vision/smooth_trial.py "$TAKE"
.venv-sim/bin/python Software-Firmware/mac/simulation/twin/replay_trial.py "$TAKE" --dry-run
```

The algorithm locks endpoints, marked anchors and detected gripper transitions. Ramer–Douglas–Peucker simplification runs between anchors with scaled wrist coordinates. It retimes segments and fits clamped, shape-preserving cubic Hermite curves between stops. The reference defaults target 20 Hz output, 25°/s on the main joints, 60°/s on the gripper and 0.4 s grasp and release dwells. Inspect measured output speeds, acceleration, anchor placement and all bounds. These parameters shape the curve and do not enforce physical limits. Speed scaling changes the requested rates.

## 5. Understand the hardware boundary

For a different build, remeasure both shelves, the arm base, joint signs, reference angles, wrist and tool geometry. Replace incompatible scene assets and revalidate geometry IDs, groups, version and hash in the [registration file](../../Software-Firmware/mac/simulation/twin/registration.json). The bundled scene predates V5-L. Its offsets map angles into the model. Keep them separate from motor zero offsets. Use `registration.local.json` for your independently reviewed installation. Keep matching local profiles on both machines.

Only `--execute` enables target streaming. It checks the profile, RS02 enable state and approach. On live hardware it also requires a local reviewed profile, a reviewed registration, matching CAN IDs, unreleased servos and a non-example trial. It reads the state again after a countdown. It never enables a joint. Review [stop behavior and residual hazards](safety.md) before considering any powered operation.

The default 3 s smoothstep ramp leads into interpolated targets at a requested 12 Hz with a 0.05° deadband. Commands are separate HTTP operations. There is no atomic seven-device transaction or continuous tracking check. GET transport failures allow up to three attempts with 0.15 / 0.30 s backoff. A motion POST is attempted once because it can take effect even if the response is lost. The socket timeout defaults to 2.5 s. The 0.4 s lag check can stop subsequent sends only after a blocked call returns. On any interruption the last command can persist.

**Local replay option.** A Pi with compatible Python, NumPy and MuJoCo wheels can run the same offline test in a separate simulation environment and use `127.0.0.1:8000` locally. This removes the workstation link from the command path. Pi-side performance and live operation of this packaged version have not been validated.
