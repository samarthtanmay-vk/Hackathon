#!/usr/bin/env python3
"""Build a single-file dashboard that runs the simulator in the browser (no server).

    python tools/build_standalone_dashboard.py            # -> dashboard/dist/drillsense_dashboard_demo.html

Open the output file directly in any browser, or share it. Everything in it is SIMULATED.
For the real rig use `python dashboard/server.py --serial COMx` instead.
"""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
STATIC = ROOT / "dashboard" / "static"
out = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "dashboard" / "dist" / "drillsense_dashboard_demo.html"

html = (STATIC / "index.html").read_text(encoding="utf-8")
sim = (STATIC / "sim.js").read_text(encoding="utf-8")
marker = "<!--STANDALONE_SIM-->"
if marker not in html:
    sys.exit("marker missing in index.html")
html = html.replace(marker, "<script>\n" + sim + "\n</script>", 1)
for mk, f in (("<!--THREE_JS-->", STATIC / "vendor" / "three.min.js"), ("<!--RIG3D_JS-->", STATIC / "rig3d.js")):
    if mk not in html:
        sys.exit(f"{mk} missing in index.html")
    js = f.read_text(encoding="utf-8").replace("</script", "<\\/script")
    html = html.replace(mk, "<script>\n" + js + "\n</script>", 1)
html = html.replace("<title>DrillSense · Operator Dashboard</title>", "<title>DrillSense · Dashboard (simulated demo)</title>", 1)
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(html, encoding="utf-8")
print(f"wrote {out} ({len(html) // 1024} KB)")
