# Upper Body Robot

A stationary right arm that replays a pickup from one recorded demonstration. Three RobStride 02 actuators position the arm. Three servos orient the wrist and a fourth closes two rack-driven jaws. A Raspberry Pi 5 handles the joints. A Mac records the demonstration and checks the path against two modeled shelves.

[**Download this project**](https://github.com/JoshMurzello/upper-body-robot/archive/refs/heads/main.zip) · [Explore the arm in 3D](https://www.joshmurzello.com/humanoid-robot.html) · [Fusion and STEP ZIP](https://github.com/JoshMurzello/upper-body-robot/releases/download/v0.1.0/V5-L-CAD.zip) · [20 STLs ZIP](https://github.com/JoshMurzello/upper-body-robot/releases/download/v0.1.0/V5-L-STLs.zip)

## Find your files

| Folder | Start here |
|---|---|
| [**General**](General/) | [Parts list](General/Single-arm-BOM.md), [Excel BOM](General/Single-arm-BOM.xlsx), [assembly](General/Guides/build.md), [wiring and safety](General/Guides/safety.md) |
| [**CAD Files**](CAD-Files/) | [Fusion and STEP assembly](CAD-Files/Assembly/), [individual STEP files](CAD-Files/STEP/), [STLs](CAD-Files/STL/), [print plates](CAD-Files/Plates/), [fit tests](CAD-Files/Fit/) |
| [**Software & Firmware**](Software-Firmware/) | [Pi controller](Software-Firmware/pi/arm_jog/), [vision](Software-Firmware/mac/vision/), [simulation](Software-Firmware/mac/simulation/), [sample recordings](Software-Firmware/sample_data/trials/red_screwdriver/) |

[![V5-L right arm with the two jaws in orange, on its extrusion stand](General/arm.png)](https://www.joshmurzello.com/humanoid-robot.html)

**Building your first arm?** Try the [single-pocket fit test](CAD-Files/Fit/01-J2-quick-fit.3mf) before printing all 20 parts. The two reprint plates cover 11 parts. Add the W2 carrier once and parts 13–20 for a complete set.

**Reading offline?** Extract the full ZIP and open [START-HERE.html](START-HERE.html) for the illustrated manual. Open [CAD-Files/Explore.html](CAD-Files/Explore.html) in a WebGL 2 browser to rotate the assembly and inspect individual parts. Keep the folders together so the Excel links work.

## Try a pickup without a robot

Use Python 3.12 in the extracted folder. This example reads the complete 47-second motion and checks it as fast as the computer allows. No camera, controller or network connection is needed after installation.

```sh
python3.12 -m venv .venv-sim
.venv-sim/bin/python -m pip install -r Software-Firmware/mac/simulation/requirements.txt
.venv-sim/bin/python Software-Firmware/mac/simulation/twin/replay_trial.py Software-Firmware/sample_data/trials/red_screwdriver/20261224-020006
```

Expect 944 frames, a nominal first-shelf gap of 62.01 mm and a minimum of 28.27 mm across three alignments. The model holds the wrist and jaws fixed and omits the screwdriver. A passing result only describes the sampled geometry. Read the [test results and limitations](General/Guides/validation.md) before interpreting those numbers.

Next, try the [simulated jog panel](General/Guides/pi.md) or [record a demonstration](General/Guides/software.md). Run the commands from the folder that contains this README. If you downloaded [v0.1.0](https://github.com/JoshMurzello/upper-body-robot/releases/tag/v0.1.0), use its [matching manual](https://www.joshmurzello.com/robot/v0.1.0/) for the earlier folder paths.

## What worked on the bench

At 0.75× playback the arm picked up and placed the screwdriver once in three attempts. The round handle slipped twice. The next mechanical test is a pair of V-groove jaw pads with a high-friction surface. The next vision steps are a Pi Camera 3 snapshot or MJPEG worker and OpenCV checks that confirm grasp before lift and release before retreat. Those checks are still planned. Playback today is open-loop at the task level.

**Prototype status.** The hardware files describe V5-L. The shelf experiment uses an earlier arm model. The code defaults to simulation and offline checks. Space in the jog page requests RS02 disable only. Use independent physical protection and read [Safety](General/Guides/safety.md) before hardware work.

For version history, asset origins, file checks and test commands see [Validation](General/Guides/validation.md).

## Licenses and credit

The [MIT License](General/Licenses/MIT.txt) covers the software. [CC BY 4.0](General/Licenses/CC-BY-4.0.txt) covers the CAD, print files, models, documentation, bill of materials and sample data. See the [licensing details](LICENSE) for mixed files and third-party materials.

Suggested credit for the design and guides

> [Upper Body Robot, V5-L right arm](https://github.com/JoshMurzello/upper-body-robot) by Josh Murzello (2026), licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

If you adapt the design, credit the original and describe your changes.
