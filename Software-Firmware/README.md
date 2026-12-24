# Software and firmware

[Project overview](../README.md) · [Setup guide](../General/Guides/pi.md) · [Recording and replay](../General/Guides/software.md) · [Safety](../General/Guides/safety.md)

Start with the [offline walkthrough](../General/Guides/software.md). Run its commands from the repository root, one level above this folder. The Pi panel starts in simulation and the replay client defaults to offline checks.

| Folder | Contents |
|---|---|
| [pi/arm_jog](pi/arm_jog/) | Python controller, browser interface and example hardware profile |
| [pi/camera](pi/camera/) · [pi/systemd](pi/systemd/) | Camera tests and optional Linux services |
| [mac/vision](mac/vision/) | Capture a demonstration and smooth its joint path |
| [mac/simulation](mac/simulation/) | MuJoCo models, [shelf checks and replay](mac/simulation/twin/) |
| [sample_data](sample_data/trials/red_screwdriver/) | Two screwdriver trajectories for offline study |
| [tests](tests/) · [env_locks](env_locks/) | Tests and original dependency snapshots |

Use the per-component requirements in the [setup guides](../General/Guides/) for installation. The [environment template](.env.example) and [profile loader](mac/profile_config.py) connect the workstation tools to their settings. This project runs on the Pi and workstation. It includes no motor firmware image to flash.

The controller’s Space key requests RS02 disable only. Servos can stay powered. Read the [stop behavior](../General/Guides/safety.md) before working with hardware.
