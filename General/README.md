# General

[Project overview](../README.md) · [CAD files](../CAD-Files/) · [Software and firmware](../Software-Firmware/)

## Plan the build

1. Open the [parts list](Single-arm-BOM.md) or [Excel workbook](Single-arm-BOM.xlsx). The workbook links to each printable model when you extract the full project.
2. Read [wiring and safety](Guides/safety.md) and check which dimensions, electrical ratings and fastener counts still need confirmation for your hardware.
3. Follow the [assembly guide](Guides/build.md). Open [Four-arm-mounts.html](Four-arm-mounts.html) in a browser for interactive views of the four link connections.

## Set up and test

- [Raspberry Pi and jog panel](Guides/pi.md)
- [Recording, smoothing and replay](Guides/software.md)
- [Controller HTTP API](Guides/api.md)
- [Revision history, test commands and model limitations](Guides/validation.md)

Open [START-HERE.html](../START-HERE.html) locally to read all the guides together. The [checksums](SHA256SUMS) cover the repository files. Run `shasum -a 256 -c General/SHA256SUMS` from the project root to check an extracted copy.

See [licensing and attribution](../LICENSE) and the [full license texts](Licenses/).
