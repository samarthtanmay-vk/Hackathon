#!/usr/bin/env python3
"""Copy the canonical UART protocol (firmware/shared) into both Arduino sketches.

Arduino IDE only compiles files inside the sketch folder, so each sketch keeps a
copy. Run this after editing firmware/shared/ds_protocol.*; `make -C firmware/tests`
fails if a copy has drifted.
"""
import pathlib
import shutil

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = ROOT / "firmware" / "shared"
DESTS = [
    ROOT / "firmware" / "glyph_c3" / "drill_bit_monitor" / "src" / "protocol",
    ROOT / "firmware" / "esp32_cam" / "drillsense_cam" / "src" / "protocol",
]

for dest in DESTS:
    dest.mkdir(parents=True, exist_ok=True)
    for name in ("ds_protocol.h", "ds_protocol.cpp"):
        shutil.copyfile(SRC / name, dest / name)
        print(f"copied {name} -> {dest.relative_to(ROOT)}")
