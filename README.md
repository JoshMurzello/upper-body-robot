# Upper Body Robot

A stationary right arm that learns a pickup from one manually guided demonstration. Three RobStride 02 actuators position the arm. Three servos orient the wrist and a fourth closes two rack-driven jaws. A Raspberry Pi 5 handles the joints. A Mac records the demonstration and checks the path against two modeled shelves.

[Build the arm](docs/build.md) · [Buy parts](hardware/Single-arm-BOM.md) · [Try a recording](docs/software.md) · [Set up the Pi](docs/pi.md) · [Review safety](docs/safety.md)

[![V5-L right arm with the two jaws in orange, on its extrusion stand](docs/arm.png)](hardware/Explore.html)

**Reading offline?** Open [START-HERE.html](START-HERE.html) for the illustrated guide, bill of materials and setup instructions.

**Explore the parts.** Extract the ZIP and open [hardware/Explore.html](hardware/Explore.html) in a WebGL 2 browser. Drag to rotate. Choose a part to see its dimensions and get its STEP or STL file. The viewer works offline. GitHub displays the HTML source.

## Try a pickup without a robot

Use Python 3.12 in the extracted folder. This example reads the complete 47-second motion and checks it as fast as the computer allows. No camera, controller or network connection is needed after installation.

```sh
python3.12 -m venv .venv-sim
.venv-sim/bin/python -m pip install -r mac/simulation/requirements.txt
.venv-sim/bin/python mac/simulation/twin/replay_trial.py sample_data/trials/red_screwdriver/20261224-020006
```

Expect 944 frames, a nominal first-shelf gap of 62.01 mm and a minimum of 28.27 mm across three alignments. The model holds the wrist and jaws fixed and omits the screwdriver. A passing result only describes the sampled geometry. Read the [test results and limitations](docs/validation.md) before interpreting those numbers.

## Choose a starting point

| Goal | Files and first step |
|---|---|
| Check a printer and fastener kit | Start with [the single-pocket test](hardware/Fit/01-J2-quick-fit.3mf). Open the [illustrated fit guide](hardware/Fit/Fit-guide.html) locally. |
| Make a first arm | Use [the workbook](hardware/Single-arm-BOM.xlsx) and [all 20 STLs](hardware/Models/). The reprint plates alone cover 11. |
| Modify a part | Get the [Fusion solids](hardware/CAD/Right-arm-V5-L.f3d), [combined STEP](hardware/CAD/Right-arm-V5-L.step) or [individual STEP files](hardware/CAD/STEP/). |
| Learn the controller | Try the [simulated jog panel](docs/pi.md) with just Flask. |
| Teach a new movement | [Record one trial, mark events, smooth and inspect](docs/software.md). |

## What worked on the bench

At 0.75× playback the arm picked up and placed the screwdriver once in three attempts. The round handle slipped twice. The next mechanical test is a pair of V-groove jaw pads with a high-friction surface. The next vision steps are a Pi Camera 3 snapshot or MJPEG worker and OpenCV checks that confirm grasp before lift and release before retreat. Those checks are still planned. Playback today is open-loop at the task level.

**Prototype status.** The hardware files describe V5-L. The shelf experiment uses an earlier arm model. The code defaults to simulation and offline checks. Space in the jog page requests RS02 disable only. Use independent physical protection and read [Safety](docs/safety.md) before hardware work.

For version history, asset origins, file checks and test commands see [Validation](docs/validation.md). See [LICENSE](LICENSE) for reuse terms.
