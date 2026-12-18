# Hackathon

Our project for the **PCB Cupid hardware hackathon** in Coimbatore.

> Project name and one-line pitch go here.

## About the project

- **Problem:** what we are solving
- **Solution:** what the board does
- **Team:** names and roles

## Repository layout

| Folder | What goes in it |
| --- | --- |
| `hardware/kicad/` | KiCad project: schematic, PCB layout, symbols, footprints |
| `hardware/cad/` | 3D / mechanical files (Fusion 360, SolidWorks, STEP exports) |
| `firmware/` | Microcontroller code |
| `datasheets/` | Datasheets for the parts we use |
| `docs/` | Notes, block diagrams, photos (`docs/images/`) |

## Bill of materials

| Part | Qty | Notes |
| --- | --- | --- |
|  |  |  |

## DrillSense software

- **Start here:** [docs/DRILLSENSE_SOFTWARE.md](docs/DRILLSENSE_SOFTWARE.md). It has the inspection report, the feature status, the design flaws and the extras.
- Firmware: [firmware/README.md](firmware/README.md) (GLYPH C3 + ESP32-CAM, build and test commands)
- Dashboard: [dashboard/README.md](dashboard/README.md) (`python dashboard/server.py --sim` to try it with no hardware)
- Before enabling the motor relay, run [docs/HARDWARE_TESTS.md](docs/HARDWARE_TESTS.md).

## Getting started

1. Clone this repo (GitHub Desktop or `git clone https://github.com/samarthtanmay-vk/Hackathon.git`).
2. Open the KiCad project in `hardware/kicad/`.
3. Build and flash the firmware from `firmware/`.

## Status

- [ ] Schematic
- [ ] PCB layout
- [ ] Enclosure / CAD
- [x] Firmware (builds; host-tested; hardware outputs gated off until bench tests pass)
- [x] Dashboard (simulator-tested)
- [ ] Demo
