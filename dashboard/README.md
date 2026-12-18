# DrillSense dashboard

A responsive web dashboard for laptop and phone. It is a single HTML page served by a small
Python server that talks to the GLYPH C3 over USB.

## Quickest look (no install)
Double-click `dashboard/dist/drillsense_dashboard_demo.html`. It runs the simulator inside the page, with no Python and no server. Rebuild it after editing the UI with `python tools/build_standalone_dashboard.py`.

## Run it
```bash
# 1) No hardware: built-in simulator (everything is marked SIMULATED)
python dashboard/server.py --sim

# 2) Real rig
pip install pyserial
python dashboard/server.py --serial COM5 --cam-url http://<esp32-cam-ip>
```
Open <http://localhost:8080>. On a phone on the same Wi-Fi, open the "phone:" address the server
prints. Python 3.9+ is needed. Apart from pyserial for real hardware, only the standard library is used.

Options: `--port`, `--host`, `--log-dir`, `--ntfy-topic`, `--baud`, `--cam-stream-url`.

## Live ESP32-CAM view
When the ESP32-CAM is on Wi-Fi (copy `secrets.example.h` to `secrets.h`), it serves an MJPEG
stream at `http://<esp32-cam-ip>:81/stream`. With `--cam-url http://<esp32-cam-ip>`, the server
pulls that stream once and shares it with every open dashboard at `/api/stream` (override the
address with `--cam-stream-url`). The live view says **LIVE STREAM** with the measured fps.
While the camera captures an inspection image, the stream pauses briefly so that both don't use
the sensor at once. In simulator mode, or with no camera, the panel shows a rendered
**SIMULATED VIEW** from the 3D model's camera position and says so. The stream proxy was tested
with a fake MJPEG source at ~17 fps; it has not been tested on the real ESP32-CAM yet (BUILD_VERIFIED).

## 3D rig view
A three.js model of the rig (vendored at `static/vendor/three.min.js`, r128, MIT; no internet
needed). It moves only from telemetry: the bit spins with the motor command, shakes with measured
RMS, the arm lifts in the inspection states, and the camera rides the orbit ring at the reported
orbit angle with the focus-servo horn at the reported focus angle. Drag to rotate, scroll to zoom,
double-click to reset. It honours "reduce motion".


## What's on screen, by priority
1. **NOW panel (top).** The current state in large text, the single thing the operator must do next,
   and only the buttons that are valid right now. The motor status shows ON / OFF / ON (dry run).
2. **Workflow track.** The 9 stages from Ready to Restart, with the current one highlighted.
3. **Stage:** the live 3D rig and the live ESP32-CAM view side by side (stacked on a phone).
4. **"NEEDED NOW" card.** The card that matters for the current state is outlined: vibration
   while drilling, inspection during review, interlocks before restart.
5. Live vibration: the KPIs, RMS/peak trend with trip markers, anomaly z-score with the trip
   line, and the raw waveform.
6. Tip inspection: the image, the four classes, UNKNOWN warning, confidence ("not provided"
   unless a calibrated model exists), who decided, and operator labelling.
7. Restart interlocks, system health, and the fault and event history.

The red alarm overlay and voice ("Drilling stop", "Change the drill tip") appear on every open
dashboard. Turn on **Voice** once per device, because browsers need a tap before they can speak.

## Phone notifications
Browser pop-ups on a phone need HTTPS, so use **ntfy** instead (free, open source):
1. Install the ntfy app and subscribe to a hard-to-guess topic, e.g. `drillsense-7f3k9q`.
2. Start the server with `--ntfy-topic drillsense-7f3k9q`.

You'll get a push when drilling stops, when an inspection result arrives, for "change the drill
tip", and when it's ready to restart. Anyone who knows the topic name can read it, so don't put
private data in it.

## Logs (your data)
`dashboard/logs/` holds:
- `raw_cycle_*.csv`: raw IMU samples per cycle, for offline analysis
- `features_*.csv`: one row per window
- `events.jsonl`: the event history
- `images/`: every inspection image, with `labels.csv` (camera or operator decision)

This folder becomes your own labelled dataset.

## Safety
The server has no start command. Starting the motor always needs the physical button. The
dashboard stop is a convenience, **not an emergency stop**.

## Tests
```bash
python -m unittest discover -s dashboard/tests -v     # server + simulator workflow
node dashboard/tests/e2e_flow.js                       # browser test (needs Playwright, server on :8090)
```
