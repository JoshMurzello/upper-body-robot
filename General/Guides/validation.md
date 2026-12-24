# Revision and validation notes

[Build guide](build.md) · [Offline walkthrough](software.md) · [Safety](safety.md)

## Which revision is this?

| Material | Scope |
|---|---|
| V5-L, December 2026 | Current right-arm print set. The Fusion source uses the design name “Redesign V3 Shorter Links + Yaw”. The 20 selected printed solids matched between v7 and v8 after export timestamp normalization. The distributed solids use v8. |
| V3 fit illustrations | Local sections of link joints for checking hardware. The W2 insert is included in the 20-part set. |
| V2 scene and shelf twin | Historical workstation reference with a fixed wrist and jaw pose during the shelf check. Re-register or rebuild it for changed geometry. |
| V3 homing experiment | Separate offline study of stop detection, shelf conflicts and fault cases. Its coordinates are specific to that simulation. |

The Fusion archive contains editable direct bodies without feature history, assembly joints or external vendor links. The STEP assembly contains the 20 printed bodies in place. Reference drive and rail shapes in the viewer are schematic. Each individual STEP was checked as one valid solid and the assembly as 20 valid solids. Each STL was checked as a closed mesh against the revision dimensions. See the [inspection table](../../CAD-Files/Assembly/inspection.json). These checks cannot establish printed fit, strength or load capacity.

## Shelf experiment

| Sample | Duration | Waypoints / frames | Path deviation | Reversals | Nominal s0 / s1 | Minimum s0 / s1 |
|---|---:|---:|---:|---:|---:|---:|
| [Primary](../../Software-Firmware/sample_data/trials/red_screwdriver/20261224-020006/trajectory_smooth.json) | 46.99 s | 42 / 944 | 0.45° | 30 → 7 | 62.01 / 101.72 mm | 28.27 / 54.74 mm |
| [Backup](../../Software-Firmware/sample_data/trials/red_screwdriver/20261224-021304/trajectory_smooth.json) | 99.56 s | 95 / 2,013 | 0.30° | 21 → 7 | 61.98 / 101.66 mm | 28.24 / 54.74 mm |

Deviation measures the greatest distance from a raw RS02 sample to the retained joint-space polyline. Reversals count sign changes above a deadband. Neither measures tool-tip accuracy. Reprocessing the two original logs reproduced the archived waypoints, frames and statistics exactly. The primary gripper command spans 9–135°. The historical bench result reported for 0.75× playback was one successful pickup and place in three tries. Two attempts lost the round handle. These outcomes predate the packaged controller changes.

The [registration](../../Software-Firmware/mac/simulation/twin/registration.json) gives the nominal and two alternative J2 offsets of 0°, −4.17345° and −6.06364°. The replay screen compares selected arm meshes against shelf groups 0 and 1, with geometry indices 41 and 74. It varies only J1–J3. Distances were compared against the original scene for 2,957 frames × 3 registrations × 2 shelves. All 17,742 sampled distances agreed within 0.000004 mm. That is numerical agreement between two representations of the same model. Physical alignment errors can be far larger.

The visual and simulation assets use project geometry and simplified reference envelopes. Detailed supplier models, linked assemblies, raw images, logs, receipts, private purchasing links, original machine configuration and unrelated trials are excluded. The package does not check continuous swept volume, all self-collisions, wrist motion, cable motion, tool length, object contact, dynamic tracking or grip force.

## Repeat the checks

Use the [simulation environment](software.md) and run these commands from the extracted project root. The homing tools write local results under `Software-Firmware/mac/simulation/v3/results`.

```sh
SIM=.venv-sim/bin/python
"$SIM" -m pip install -r Software-Firmware/pi/arm_jog/requirements-sim.txt
"$SIM" -m unittest discover -s Software-Firmware/tests -v
"$SIM" -m unittest discover -s Software-Firmware/mac/simulation -v
"$SIM" Software-Firmware/mac/simulation/v3/run.py --test
"$SIM" Software-Firmware/mac/simulation/v3/run.py
"$SIM" Software-Firmware/mac/simulation/v3/audit.py
shasum -a 256 -c General/SHA256SUMS
```

Expect 10 package tests and six illustrative-arm tests. The homing study deliberately blocks a frozen signal, missing stop, bad reference and straight shelf-crossing route. No Pi or camera is required. The physical controller, powered stop system and camera captures have not been requalified with this distribution.

## Dependency and asset origins

- [Pi requirements](../../Software-Firmware/pi/arm_jog/requirements.txt) pin the [RobStride Dynamics SDK](https://github.com/ROBSTRIDE-DYNAMICS/Robstride-Dynamics-Python-SDK/tree/2abbcd6e4b05e4e9d701ff2a9137af56a70c6d11) to the revision matching the installed Python modules. The Pi also uses Flask, python-can, ServoKit, NumPy and tqdm. Install those dependencies through their own distributions.
- [Simulation](../../Software-Firmware/mac/simulation/requirements.txt) uses MuJoCo and NumPy. The shelf MJCF file carries its own geometry. The older V2 and V3 models load their adjacent mesh directories. Keep the directory tree intact.
- [Recording](../../Software-Firmware/mac/vision/requirements.txt) uses OpenCV and NumPy. Kinect v1 support loads [libfreenect](https://github.com/OpenKinect/libfreenect) through ctypes. The optional Pi camera uses system packages.
- [Environment snapshots](../../Software-Firmware/env_locks/) preserve the three original environments for diagnosis. The Pi snapshot includes system packages. The SDK's machine-local reference was replaced with the matching public commit. Use the smaller per-component requirements for installation.
- Third-party libraries and products retain their own licenses and trademarks. Product links are sourcing references. Check the [project terms](../../LICENSE) before sharing.
