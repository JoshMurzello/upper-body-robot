# Build the V5-L right arm

[Parts and vendors](../Single-arm-BOM.md) · [Spreadsheet](../Single-arm-BOM.xlsx) · [Part viewer](../../CAD-Files/Explore.html) · [Wiring and safety](safety.md)

This is a one-arm prototype. Start by checking fit with the printer and fasteners you have. The 20 numbered parts match across the viewer, bill of materials, [STLs](../../CAD-Files/STL/) and [STEP solids](../../CAD-Files/STEP/). All dimensions are in millimeters. Extract the full folder before opening the workbook or HTML guides.

## Choose the print set

| Your starting point | What to print |
|---|---|
| Bare workbench | One each of 01–20. Part 12 is W2. |
| Existing compatible base, wrist and gripper | [Two V5-L plates](../../CAD-Files/Plates/Reprint-01-11.3mf) plus one W2 if needed. Inspect reused parts 13–20 for damage and confirm fit. |
| Checking one interface | Use the [fit projects](../../CAD-Files/Fit/) or the seven [separate test meshes](../../CAD-Files/Fit/STL/). |

Plate 1 covers housing, shoulder mount, Pi cover and cable trays (01–05). Plate 2 covers the elbow and links (06–11). The slicer estimate of 381.52 g of PLA covers these revised parts only. Budget separately for retained parts, supports, W2 and tests. Check the J1 mount and upper arm for unsupported overhangs. Review the printer, build surface, material, nozzle, wall count, orientation and supports before slicing. Slice locally and inspect the preview. A saved printer preset does not establish structural strength.

## Prove the fit first

Open [Fit-guide.html](../../CAD-Files/Fit/Fit-guide.html) and [Four-arm-mounts.html](../Four-arm-mounts.html) locally. The original V3 labels refer to the link design family. The sections show the nut pockets and screw paths, with some geometry cut away for visibility.

1. Slice [01 J2 quick fit](../../CAD-Files/Fit/01-J2-quick-fit.3mf) at 100% using the settings planned for the full links. Keep the pieces separate. Let them cool. Compare several DIN 934 M3 nuts with the slots before sanding. Try a nut on the screw first.
2. Stand the nut on edge with the flats against the slot walls. Align the through-hole, seat the mating piece and start the screw by hand. Check driver clearance. A spinning nut, white stress marks or a screw that binds means the fit needs correction.
3. Try [02 complete J2 ring](../../CAD-Files/Fit/02-J2-full-ring.3mf). Dry-fit the empty collar over its square key. It should sit flat without rocking. Load all four nuts. Start the four screws loosely, then snug opposite pairs. The design allows 0.20 mm per side. Actual fit depends on the print.
4. Try [03 wrist](../../CAD-Files/Fit/03-Wrist-fit.3mf). W1 and W3 are test sections. W2 is the full removable nut carrier, also supplied as part 12. Count it once. Check the 7.7 mm center opening against the harness and connectors before closing the joint.

The [tolerance project](../../CAD-Files/Plates/Tolerance.3mf) is a supplementary slicer file. Use the three numbered fit projects for the sequence above.

## Lay out the fasteners

| Interface | Parts | Button screws | Nuts |
|---|---|---|---|
| J2 output to upper arm | 07 to 08 | 4 × M3 × 8 | 4 |
| Upper arm to elbow housing | 08 to 09 | 4 × M3 × 8 | 4 |
| Elbow output to forearm | 10 to 11 | 4 × M3 × 8 | 4 |
| Forearm to fixed yaw mount | 11, 12 and 14 | 4 × M3 × 12 | 4 |

These four connections use M3 × 0.5 thread and 16 nuts, nominally 5.5 mm across flats and 2.4 mm thick. The modeled stack uses no washers. Check thread engagement, head seating and tip clearance. Keep actuator, horn, camera and extrusion hardware in separate trays. The installed lengths and counts for those interfaces remain open. Verify them on the actual components before ordering or tightening.

## Assemble with power isolated

1. **Stand.** Dry-fit the four 2020 extrusions to base 13, housing 01 and J1 mount 02. Check T-nut access before closing the column. CAD uses 457.2 mm rails. The purchased kit lists 400 mm. Measure your rails, bench height and reach. That difference changes the shelf registration. Secure the base against tipping and support the arm independently.
2. **Shoulder.** Locate the pitch actuator in 02. Attach the J2 case mount 06 to the J1 output, then the roll actuator and its connection 07. Identify the moving flange and fixed housing from the motor drawing. Record the orientation and cable exit for each actuator. Use the manufacturer's mounting and depth limits.
3. **Elbow.** Fit 07–08–09 with the dry-fit sequence above. Seat the elbow actuator in 09, couple 10 to its output and join 10–11. Support the distal link while fitting the hardware. Inspect each joint for interference and bottomed screws.
4. **Wrist.** Route the harness before seating W2 and 14. The yaw yoke 15 carries pitch. The pitch yoke 16 carries roll. Gripper mount 17 follows roll. Verify servo travel, horn spline and centering individually before locking the horns to the prints. The example assumes 270° servos. Check your actual kit, particularly if it contains 180° variants.
5. **Jaws.** Fit racks 19 and 20 opposite each other around the 20-tooth pinion 18. The design suggests four 3 × 70 mm guide rods. Confirm the stock, depth and installed count. With the drive disengaged, check free travel and symmetric closure. Re-index if one jaw reaches its stop early. A printed stop is no substitute for a calibrated command limit.
6. **Controller and harness.** Fit the Pi and cover 03, then trays 04 and 05. Keep cooling paths clear. Leave service loops at the joints, isolate sharp edges and restrain the CSI ribbon and power cables separately. Check for rub, pinching and tension across the intended envelope without forcing a geared joint.

Inspect the load path, fasteners and harness again before any electrical checks. For an unfamiliar build, start with the [software-only walkthrough](software.md). The [wiring notes](safety.md) list the unresolved electrical ratings and stop behavior.
