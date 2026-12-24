# Single right arm bill of materials

The assembled arm used three RobStride 02 actuators and four Miuzei servos. The December 20 V5-L revision keeps the wrist, gripper and base. It changes the mounts, links, controller cover and cable routing. Hardware marked **V5-L design** comes from the CAD assembly. The final installed count has not been checked.

**Link labels** distinguish product pages, matching packs, examples and searches. The workbook includes two historical three-motor batch costs in USD. Only one set is needed and neither price covers a complete arm. Pack quantities include spares. Count a kit only once.

[Build guide](Guides/build.md) / [Offline parts viewer](../CAD-Files/Explore.html) / [Excel workbook](Single-arm-BOM.xlsx) / [Four link connections and assembly sequence](Four-arm-mounts.html)

## Actuators and electronics

| Part | Qty for one arm | Evidence | Link | Pack or specification | Use |
|---|---:|---|---|---|---|
| RobStride 02 actuator | 3 | Fitted | [Seeed](https://www.seeedstudio.com/Robostride-02-Actuator-p-6665.html) | SKU 100064875 | Two shoulders and one elbow. Each unit includes its motor driver, reducer and encoders. |
| XT30 (2+2) motor lead | 3 | Included | [Pack list](https://www.seeedstudio.com/Robostride-02-Actuator-p-6665.html) | One per RS02 | Each pigtail carries motor power and CAN. The Seeed pack lists one cable per motor. |
| Miuzei 25 kg, 270° servo | 4 | Fitted | [Amazon](https://www.amazon.com/dp/B0C5LTKBD4) | 2 × two-packs | Yaw, pitch, roll and grip use one each. One pack is documented. Four channels are confirmed. |
| 25T servo horns | 4 | Kit / CAD | [Servo kit](https://www.amazon.com/dp/B0C5LTKBD4) | One per servo | The kits include horns. Confirm the mounting pattern of the fitted horns before buying extras. |
| HUAREW PCA9685 | 1 | Fitted | [Amazon](https://www.amazon.com/dp/B0CRV3MK14) | Two boards per pack | 16-channel PWM driver. Yaw, pitch, roll and grip use channels 0 through 3 respectively. |
| ZORZA 5 V / 5 A UBEC | 1 | Fitted | [Amazon](https://www.amazon.com/dp/B0CQ1R55BV) | Two per pack | One regulator supplies the servos. Input rating and simultaneous load remain unverified. |
| DSD TECH SH-C30A | 1 | Fitted | [DSD TECH](https://www.deshide.com/product-details_SH-C30A.html) / [Amazon match](https://www.amazon.com/dp/B0BQ5G3KLR) | USB-A to CAN | Pi to the three RS02s. The adapter has a built-in switchable 120 Ω terminator. |

## Frame, wrist and hardware

| Part | Qty for one arm | Evidence | Link | Pack or specification | Use |
|---|---:|---|---|---|---|
| Black 2020 T-slot rails | 4 | Purchased | [Pack match](https://www.amazon.com/dp/B08Y8N7FD1) | 4 × 400 mm | 20 × 20 mm European profile. CAD uses 457.2 mm. The order specifies 400 mm. |
| Taiss M5 hardware | 1 | Purchased | [Pack match](https://www.amazon.com/dp/B0DZHKXHL5) | 275-piece kit | M5 sliding T-nuts, washers and 8, 10 and 12 mm screws. These are kit sizes. |
| LEPEVNEY steel rods | 4 | Inferred | [Size search](https://www.amazon.com/s?k=LEPEVNEY+3mm+x+70mm+Stainless+Steel+Rods+10+Pcs) | 3 × 70 mm, 10-pack | Two guides per jaw across the center bridge. Stainless stock size is confirmed. Count follows CAD and footage. |
| M3 × 8 button screws | 12 | V5-L design | [Kit match](https://www.amazon.com/dp/B0CQJZCC9T) | Kadrick kit | Four per connection at J2, the upper elbow and the lower elbow. |
| M3 × 12 button screws | 4 | V5-L design | [Same kit](https://www.amazon.com/dp/B0CQJZCC9T) | Same M3 kit | Four at the wrist. Use the W2 carrier listed in Prints. |
| M3 hex nuts | 16 | V5-L design | [Same kit](https://www.amazon.com/dp/B0CQJZCC9T) | Same M3 kit | DIN 934, 5.5 mm across flats, 2.4 mm thick. One per link screw. |
| RS02 mounting hardware | 3 sets | Check count | [Motor docs](https://robstride.com/products/robStride02) | Housing and output | The link screws above exclude the actuator screws. See Fit and cost for the CAD hole counts. |
| Servo and horn screws | 4 sets | Check count | [Servo kit](https://www.amazon.com/dp/B0C5LTKBD4) | Four mounting sets | Include case fasteners, horn retainers and horn-to-print screws. Exact sizes and counts are open. |
| Camera mounting screws | 1 set | Check count | [Assortment](https://www.mcmaster.com/products/metric-machine-screw-assortments) | Small metric hardware | Hardware is visible at the gripper camera. The thread and length are unconfirmed. |
| Base clamp | 1+ | Seen | [Examples](https://www.mcmaster.com/products/bar-clamps/) | Bar clamp | A clamp and cable ties secure the printed base in the bench footage. Size and final count are open. |
| PLA filament | 1 lot | Used | [Example](https://store.sunlu.com/products/sunlu-basic-filament-collection-for-usa) | 1.75 mm, black / white | Standard PLA. A SUNLU two-pack was collected. The exact spools used on this arm are unknown. |

## Harness and assembly supplies

| Part | Qty for one arm | Evidence | Link | Pack or specification | Use |
|---|---:|---|---|---|---|
| DC output leads | 1 pair | Seen | [Type search](https://www.amazon.com/s?k=bench+power+supply+output+leads+fork+spade+red+black) | Red and black | A pair of terminal leads connects the bench supply to the harness. Gauge and length are open. |
| Power wire and returns | 1 lot | Used | [Examples](https://www.adafruit.com/category/282) | Stranded wire | Motor branches and the regulator feed. The catalog shows wire types only. Gauge and lengths are open. |
| CAN-H and CAN-L | 1 pair | Used | [Type search](https://www.amazon.com/s?k=flexible+twisted+pair+CAN+bus+cable) | Twisted pair | One CAN trunk with three taps. Length and wire gauge are unrecorded. |
| 120 Ω termination resistor | 1 | On hand | [Example](https://www.amazon.com/dp/B0BDKVDVFH) | One loose resistor | Far-end replacement in the wiring notes. Installation is unconfirmed. The older three-resistor group is separate. |
| Pi to PWM board jumpers | 4 | Wiring record | [Example](https://www.adafruit.com/product/4447) | Four signal leads | 3.3 V, SDA, SCL and ground. Jumper length and connector style may vary. |
| OE jumper | 1 | Wiring record | [Example](https://www.adafruit.com/product/4447) | One short lead | Local output-enable to ground jumper at the PCA9685. |
| Servo leads | 4 | Included | [Servo kit](https://www.amazon.com/dp/B0C5LTKBD4) | One per servo | One three-wire lead per servo. No separate extension count was verified. |
| WAGO 221 assortment | 1 | Prototype | [Pack match](https://www.amazon.com/dp/B0BRBPSM9Q) | 35-piece case | 221-2401, 412, 413 and 415. Used during prototyping. The later harness has soldered splices. |
| Electronics solder | 1 lot | Used | [Example](https://www.adafruit.com/product/734) | Splice material | Exact alloy and length are unknown. |
| Flux | 1 lot | Build notes | [Example](https://www.adafruit.com/product/3468) | Soldering aid | Brand and amount are unknown. |
| Heat-shrink tubing | 1 lot | Seen | [Example](https://www.adafruit.com/product/4559) | Assorted sizes | Covers individual splices in the motor and control harness. |
| Cable ties | 1 lot | Seen | [Examples](https://www.mcmaster.com/products/cable-tie-kits/) | Small nylon ties | Secures the PWM board, cable runs and parts of the stand. |
| Electrical tape | 1 roll | Seen | [Type search](https://www.amazon.com/s?k=electrical+tape+black+vinyl) | Harness wrap | Tape is visible at the shoulder and controller. Material and amount are unconfirmed. |

## Reused controller and bench equipment

| Part | Qty for one arm | Evidence | Link | Pack or specification | Use |
|---|---:|---|---|---|---|
| Raspberry Pi 5 | 1 | On hand | [Raspberry Pi](https://www.raspberrypi.com/products/raspberry-pi-5/) | Single-board computer | Runs arm control and the wrist camera. RAM capacity is unconfirmed. |
| Pi USB-C power supply | 1 | On hand | [Example](https://www.raspberrypi.com/products/27w-power-supply/) | Separate Pi power | The official 27 W unit is a reference. The fitted charger model was not established. |
| Pi active cooler | 1 | Seen | [Model match](https://www.raspberrypi.com/products/active-cooler/) | Fan and heatsink | The Pi carries an active fan and finned heatsink in the build footage. |
| microSD card | 1 | On hand | [Example](https://www.raspberrypi.com/products/sd-cards/) | Pi storage | Capacity, speed and exact card are unknown. |
| NANKADF DC supply | 1 | On hand | [Brand search](https://www.amazon.com/s?k=NANKADF+programmable+DC+bench+power+supply+adjustable+USB) | Programmable bench unit | The display shows 25.00 V in the test clip. Model and maximum current are unverified. |
| Mac laptop | 1 | On hand | [Apple](https://www.apple.com/mac/) | Shared host | Development, browser interface and Kinect processing. Shared workshop equipment. |
| Shelf or bench | 1 | On hand | [Type search](https://www.amazon.com/s?k=wire+shelf+workbench) | Stationary support | The base is clamped to a shelf. The existing cart and its drive are outside this arm BOM. |

## Vision equipment used in tests

| Part | Qty for one arm | Evidence | Link | Pack or specification | Use |
|---|---:|---|---|---|---|
| Pi Camera Module 3 Wide | 1 | On hand | [Raspberry Pi](https://www.raspberrypi.com/products/camera-module-3/?variant=camera-module-3-wide) | Wrist camera | Mounted on the gripper. Optional for manual control. |
| Pi camera ribbon | 1 | Seen | [Raspberry Pi](https://www.raspberrypi.com/products/camera-cable/) | 22 to 15 pins | Standard-to-mini camera cable at the Pi 5. Exact length is unconfirmed. |
| Arducam CSI extenders | 1 | Seen | [Arducam](https://docs.arducam.com/Camera-Extension-Solution/HDMI-Extension-Kit/) | Two-board set | One board at the Pi and one at the camera. The project used this extension for wrist vision. |
| Camera-side ribbon | 1 | Seen | [Example](https://www.adafruit.com/product/2087) | 15 to 15 pins | Connects the camera to the distal adapter. Check kit contents before ordering separately. |
| HDMI extension cable | 1 | Used | [Example](https://www.adafruit.com/product/608) | Passive HDMI cable | Connects the two Arducam boards. The installed length is unconfirmed. |
| Xbox 360 Kinect v1 | 1 | On hand | [Model match](https://www.gamestop.com/gaming-accessories/controllers/xbox-360/products/microsoft-xbox-360-kinect-sensor-without-ac-adapter/909030.html) | Depth and RGB sensor | Separate depth experiment. The sensor sits above the central housing. |
| Powered Kinect adapter | 1 | Used | [Example](https://xyab.com/products/usb-ac-adapter-for-microsoft-xbox-360-kinect) | Xbox 360 to USB | External power and USB breakout for the Xbox 360 sensor. Brand is unconfirmed. |
| USB-C hub | 1 | Used | [Example](https://www.adafruit.com/product/6533) | USB-A to Mac | Used between the Kinect adapter and Mac. Exact hub model is open. |
| Logitech C920 USB camera | 1 | Optional recorder | External side view | USB to workstation | Added here after the workbook snapshot. The recorder can run without cameras. |

## Printed parts

The right arm uses 11 pieces in the revised two-plate project, one removable W2 insert and eight retained parts. The [individual STL files](../CAD-Files/STL/) use millimeters. Each file contains one mesh. Review orientation and supports in your slicer. Plate 1 and plate 2 together use an estimated 381.52 g of PLA, excluding W2, the retained pieces, supports and previous iterations. The slicer flagged cantilevers on the J1 mount and upper arm.

| Part | Qty | Source | Model | Use |
|---|---:|---|---|---|
| Central housing | 1 | Reprint plate 1 | [STL 1](../CAD-Files/STL/01-Central-housing.stl) | Pi backing and Kinect mount are part of the housing. |
| Right J1 mount | 1 | Reprint plate 1 | [STL 2](../CAD-Files/STL/02-Right-J1-mount.stl) | Shoulder socket on the stand. |
| Pi 5 snap cover | 1 | Reprint plate 1 | [STL 3](../CAD-Files/STL/03-Pi-5-snap-cover.stl) | Holds the controller at the stand. |
| Upper J1 cable tray | 1 | Reprint plate 1 | [STL 4](../CAD-Files/STL/04-Upper-J1-cable-tray.stl) | Upper cable tie point. |
| Lower J1 cable tray | 1 | Reprint plate 1 | [STL 5](../CAD-Files/STL/05-Lower-J1-cable-tray.stl) | Lower cable tie point. |
| J2 mount | 1 | Reprint plate 2 | [STL 6](../CAD-Files/STL/06-J2-mount.stl) | Connects the J1 output to the J2 case. |
| J2 connection | 1 | Reprint plate 2 | [STL 7](../CAD-Files/STL/07-J2-connection.stl) | Attaches the J2 output to the upper arm. |
| Upper arm | 1 | Reprint plate 2 | [STL 8](../CAD-Files/STL/08-Upper-arm.stl) | Five rows of hexagonal openings. |
| J3 mount | 1 | Reprint plate 2 | [STL 9](../CAD-Files/STL/09-J3-mount.stl) | Elbow socket at the end of the upper arm. |
| J3 connection | 1 | Reprint plate 2 | [STL 10](../CAD-Files/STL/10-J3-connection.stl) | Connects the elbow output to the forearm. |
| Forearm | 1 | Reprint plate 2 | [STL 11](../CAD-Files/STL/11-Forearm.stl) | Four rows of hexagonal openings. |
| W2 wrist nut carrier | 1 | Wrist fit test | [STL 12](../CAD-Files/STL/12-W2-wrist-nut-carrier.stl) | Use the full-size W2 insert once. W1 and W3 are test pieces. |
| Four-leg base | 1 | Reuse | [STL 13](../CAD-Files/STL/13-Four-leg-base.stl) | Supports the extrusion column on the work surface. |
| Fixed yaw mount | 1 | Reuse | [STL 14](../CAD-Files/STL/14-Fixed-yaw-mount.stl) | Holds the yaw servo at the end of the forearm. |
| Yaw yoke | 1 | Reuse | [STL 15](../CAD-Files/STL/15-Yaw-yoke.stl) | Carries the pitch servo. |
| Pitch yoke | 1 | Reuse | [STL 16](../CAD-Files/STL/16-Pitch-yoke.stl) | Carries the roll servo. |
| Gripper mount | 1 | Reuse | [STL 17](../CAD-Files/STL/17-Gripper-mount.stl) | Holds the grip servo, rod supports and wrist camera. |
| 20-tooth pinion | 1 | Reuse | [STL 18](../CAD-Files/STL/18-20-tooth-pinion.stl) | Drives both finger racks. |
| Finger rack 1 | 1 | Reuse | [STL 19](../CAD-Files/STL/19-Finger-rack-1.stl) | First jaw and rack form one part. |
| Finger rack 2 | 1 | Reuse | [STL 20](../CAD-Files/STL/20-Finger-rack-2.stl) | Opposite jaw and rack form one part. |

## Assembly details

- The four link connections use twelve M3 × 8 mm screws, four M3 × 12 mm screws and sixteen M3 nuts. M3 pitch is 0.5 mm. The modeled link joints use button heads without washers. The actuator, servo and frame hardware is separate.
- The RS02 mounting patterns in the design have nine housing bores on J1 and J3, and six output bores on the J2 and J3 connections. Treat these as geometry references. The fasteners actually fitted at these and the other motor interfaces still need an inventory.
- The original CAN harness drawing shows twelve WAGO blocks. The later harness uses soldered splices. The older far-end termination used a 330 Ω, a 220 Ω and a 1 kΩ resistor in parallel. The revised drawing calls for a single 120 Ω part in place of the group. The installed version is unverified.
- The wiring drawing shows a DC fuse and cutoff. Their presence and ratings remain unverified, so neither is counted as fitted.
- Workshop access included an FDM printer, hex keys, screwdrivers, calipers, a multimeter, soldering equipment and hand tools. The setup screen, keyboard kit, second arm, tactile sensor experiment and task cube are outside this parts list.
