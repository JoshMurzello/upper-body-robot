# Raspberry Pi and jog panel

[Wiring and stop behavior](safety.md) · [Record and replay](software.md) · [HTTP contract](api.md)

## Try the controls locally

From the repository root on a workstation or Pi, use a fresh environment. The simulator needs only Flask. It serves the same controls without importing the hardware drivers.

```sh
python3 -m venv .venv-jog
.venv-jog/bin/python -m pip install -r Software-Firmware/pi/arm_jog/requirements-sim.txt
.venv-jog/bin/python Software-Firmware/pi/arm_jog/app.py --sim
```

Open [the local panel](http://127.0.0.1:8000/) and confirm **SIM**. In simulation, enable a joint, select it with 1–7, and use the arrow keys for a small step. Save and delete a practice pose. Check [the state JSON](http://127.0.0.1:8000/api/state). Stop with Ctrl+C. Simulation uses separate `config.sim.json` and `poses.sim.json` files and initially reads the example. It approximates position changes without modeling torque, stalls or gravity.

Disconnect unused gamepads. Start requests enable-all, B requests RS02 disable and X releases servos even without the left bumper held. LB gates gamepad jogging and LB + Y requests Home. Space in the page only requests RS02 disable. [Read the safety notes](safety.md).

## Prepare a dedicated Pi

The original setup used a Pi 5, Python 3.13.5, I²C, a USB–CAN adapter presenting `can0` and a PCA9685. Run from the project root on the Pi. System packages give the optional camera tests access to libcamera.

```sh
sudo apt update
sudo apt install git python3-venv iproute2 can-utils i2c-tools
python3 -m venv --system-site-packages Software-Firmware/pi/arm_jog/.venv
Software-Firmware/pi/arm_jog/.venv/bin/python -m pip install -r Software-Firmware/pi/arm_jog/requirements.txt
Software-Firmware/pi/arm_jog/.venv/bin/python -m pip check
Software-Firmware/pi/arm_jog/.venv/bin/python Software-Firmware/pi/arm_jog/app.py --sim
```

Enable I²C using the Pi's interface settings and ensure the controller account can access the bus. Check `ls -l /dev/i2c-*` and `ip -details link show can0`. A missing interface calls for checking the adapter, USB connection and SocketCAN driver. Changing the app's JSON cannot create a Linux interface.

### CAN after a reboot

The prototype required manual setup at 1,000,000 bit/s after reboot. Use a dedicated interface and verify the bitrate against every device. Bringing the link down interrupts all traffic. Only configure it while the mechanism is secured, motion energy is isolated and no other client is using it.

```sh
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details -statistics link show can0
```

On bus-off, missing responders or unexpected errors, stop and inspect wiring, termination, power and IDs. The application checks for an available bus and expects all three motors to respond. Look at individual device errors even when the controller says connected.

### Optional services

The [CAN unit](../../Software-Firmware/pi/systemd/arm-can0.service) configures only the interface. The [panel unit](../../Software-Firmware/pi/systemd/arm-jog.service) runs **simulation only**, with no automatic retry. Review `command -v ip`, the device name, the example account `arm` and the checkout at `/opt/upper-body-robot`. Change the templates to match your installation. The account must be able to run the virtual environment and write its local pose and configuration files. Keep it unprivileged.

```sh
sudo install -m 0644 Software-Firmware/pi/systemd/arm-can0.service Software-Firmware/pi/systemd/arm-jog.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable arm-can0.service
sudo systemctl start arm-jog.service
systemctl status arm-jog.service
```

Enabling the CAN unit schedules setup at boot. The earlier commands handle the current boot. Stop the manual simulator before running a second instance on the same port. Inspect `journalctl -u arm-jog.service` if the panel fails. Leave live operation attended and separate from boot.

### Access from a workstation

The development server binds to loopback. It has no login. Do not expose the port to the LAN or Internet. Use a trusted Pi account, check the SSH host key and keep the tunnel terminal open. Stop any local panel occupying the same port first.

```sh
ssh -N -L 127.0.0.1:8000:127.0.0.1:8000 USER@PI_HOST
```

Open the local panel URL above. Prefer wired Ethernet and reserve the Pi address in the router's DHCP settings. On a Pi managed by NetworkManager, inspect the active profile with `nmcli connection show --active`. If necessary use `sudo nmcli connection modify "YOUR_WIFI_PROFILE" 802-11-wireless.powersave 2`. Apply during maintenance because reconnecting interrupts the tunnel. See the [NetworkManager settings reference](https://www.networkmanager.dev/docs/api/latest/nm-settings-nmcli.html).

### Local hardware profile

Copy [config.example.json](../../Software-Firmware/pi/arm_jog/config.example.json) to `Software-Firmware/pi/arm_jog/config.json` only for a new installation. Preserve existing calibration. The example records the prototype mapping.

| Joint | Bus | Logical ID |
|---|---|---|
| Shoulder pitch | CAN 127 | `j1_shoulder_pitch` |
| Shoulder roll | CAN 2 | `j2_shoulder_roll` |
| Elbow | CAN 3 | `j3_elbow` |
| Wrist yaw | PCA 0 | `s1_wrist_yaw` |
| Wrist pitch | PCA 1 | `s2_wrist_pitch` |
| Wrist roll | PCA 2 | `s3_wrist_roll` |
| Gripper | PCA 3 | `s4_gripper` |

The active driver uses ServoKit on I²C address 64 (0x40). Ignore the alternate GPIO fields for this wiring. Check each actual channel, travel range, pulse endpoints, Home position and grip limit. RS02 user angles equal `degrees((raw_rad - zero_offset_rad) × direction)`. Save your measured values and confirm the [review checklist](safety.md) before marking `calibration_reviewed` true. Keep a matching private copy on the workstation. Revisit registration after changing any zero. The [pose file](../../Software-Firmware/pi/arm_jog/poses.example.json) is an example only.

The Pi command line defaults to simulation. Both `--scan` and `--hardware` require a reviewed local file and contact the bus. Hardware startup attempts drive disable and initializes servo channels. Support the arm first. Do not mix this server with another program controlling the same devices. See the [API](api.md) for commands with side effects.

### Optional wrist camera

With the Camera Module 3 installed according to its ribbon and connector instructions, install `python3-picamera2` and `python3-opencv` with apt. Run `python3 ../../Software-Firmware/pi/camera/camera_test.py` from a fresh folder like `trials/camera` under the project root. It writes `test_frame.jpg`. The companion `camera_loop.py` saves every 30th capture until interrupted. These utilities are separate from the Mac recorder. Avoid recording other people or private surroundings.
