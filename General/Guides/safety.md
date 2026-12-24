# Wiring and safety

[Build](build.md) · [Controller](pi.md) · [Model limits](validation.md)

**Support the arm before connecting, disabling or removing power.** Gravity can drop a link or a load. Keep hands and bystanders clear of the sweep, pinch points, rack gears and possible drop zone. Secure the base and arrange guarding and an independent physical stop that addresses both drive and servo energy. Have a qualified person assess the installation, stopping behavior and gravity hazards before powered work. [OSHA robotics guidance](https://www.osha.gov/robotics/) provides background on risk assessment and safeguarding.

## What the controls actually do

| Action | Effect and remaining hazard |
|---|---|
| Space in jog UI, gamepad B, Disable RS02 | Asks the server to disable the three RS02s. The wrist and gripper can remain driven. A text field, lost focus, a blocked request or network failure can prevent the request. The recorder uses Space to **start recording**. |
| Release Servos | Asks the driver to stop pulses. The power rail remains connected. A servo can move under load. A concurrent Home, pose or replay can command it again. |
| Disconnect, closing a browser, Ctrl+C | Disconnect attempts to release outputs and close the bus. Closing a browser does not stop the controller. Interrupting replay stops new targets. Last accepted targets may persist. |
| Home, saved poses, reconnect | Home commands configured angles and can move servos even when RS02s are disabled. A released servo may jump directly to its first command. A reconnect initializes outputs and attempts RS02 disable. Support the arm first. |

None of these controls is a safety-rated emergency stop. Keep the physical stop accessible to a local observer. Do not depend on Wi-Fi, Ethernet, an SSH tunnel, polling or software flags for protection. A lost response leaves delivery uncertain. Isolate energy, verify the state independently and review what happened before restarting. Avoid concurrent jog, gamepad and replay sessions.

## Electrical map of the prototype

This is a record of the four-servo harness. It does not establish the ratings or suitability of any substitute. The older three-servo drawing is obsolete.

```mermaid
flowchart LR
  USBC[Separate USB-C supply] --> Pi[Pi 5]
  Pi -->|USB| CAN[SH-C30A]
  CAN -->|CAN H/L trunk with short taps| J[RS02 J1 / J2 / J3]
  Pi -->|I2C + 3.3 V logic + reference| PWM[PCA9685]
  Pi -->|CSI| Cam[Camera 3]
  DC[Protected motor distribution] -->|Parallel DC branches| J
  Reg[Verified regulated 5 V servo supply] -->|V+ and return| PWM
  PWM -->|Channels 0 to 3| S[Yaw / pitch / roll / grip]
```

| Pi physical pin or port | Board or cable function |
|---|---|
| 1, 3.3 V | PCA9685 VCC logic supply |
| 3, GPIO2 | SDA1 |
| 5, GPIO3 | SCL1 |
| 6, ground | Common signal reference |
| USB | SH-C30A adapter to SocketCAN |
| CSI | Wrist camera ribbon and optional matched extender pair |

The prototype used I²C address 0x40, 50 Hz PWM and a local OE-to-ground jumper. OE low permits outputs. Each servo uses signal, regulated V+ and return. Verify the actual board markings, connector orientation and voltage with the board vendor. See the [logic and servo pinout](https://learn.adafruit.com/16-channel-pwm-servo-driver/pinouts) and [Raspberry Pi header reference](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio).

**Motor power and servo power.** The bench used a nominal 25 V motor bus, separate Pi USB-C supply and a regulator labeled 5 V / 5 A for the servos. The regulator's input and transient ratings, aggregate stall load, wire gauge, connector and PCB current limits, fuse and cutoff installation remain unverified. Do not connect that regulator to a motor supply on the strength of this record. Have the power distribution, overcurrent protection, isolation and regenerative energy handling checked against the actual component ratings. Never feed the motor bus into the Pi, PCA9685 or servos. Keep V+ separate from logic VCC and Pi supply pins. Use rated load returns. A Pi ground jumper cannot carry load current.

**CAN.** The bench used one twisted H/L trunk from the adapter past J1 and J2 to J3 with short taps. Identify each unplugged pigtail by continuity and the correct manufacturer's connector view. Colors and mirrored faces can mislead. Count any internal terminators. One 120 Ω across the pair at each physical end gives about 60 Ω H-to-L with all power and USB disconnected. Do not leave the older resistor group in parallel with a replacement. A resistance check alone cannot verify pinout. See [NI’s termination guide](https://www.ni.com/en/support/documentation/supplemental/09/can-physical-layer-and-termination-guide.html).

## Before motion

- Isolate all energy sources for wiring and continuity work. Check polarity, unintended shorts, branch protection and strain relief. Verify regulated output with the loads disconnected. Remove test leads before operation.
- Check the exact motor manuals and control mode. Keep the arm supported even when torque is off. External rotation can generate voltage. Avoid forcing geared joints. See the [RS02 manual](https://files.seeedstudio.com/products/RobStride/Product%20Literature/RS02/RS02User%20Manual251112.pdf).
- Independently verify the IDs, direction, zero, mechanical stops, cable travel, software ranges, speed, acceleration, servo pulses and horn index for each device. Keep safeguards active. Never transplant someone else's calibration. The two review flags are operator acknowledgments with no physical sensing.
- The example gripper range is 9–167.5° on this assembly. A clamped or stalled servo can draw sustained current and overheat. Stop if a jaw binds, buzzes, heats or reaches a hard stop. Rework the mechanics or grip before trying again.
- Check the entire swept volume of the actual wrist, gripper, payload, tool tip and cables, including the approach, start ramp and retreat. A long screwdriver can hit a shelf while the model reports clearance. A sampled, fixed-wrist check cannot authorize motion.
- Keep a record of actual calibration and independent stop tests for each rebuild. A changed horn, rail, pose reference or fixture invalidates the old assumptions.
