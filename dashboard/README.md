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

Options: `--port`, `--host`, `--log-dir`, `--ntfy-topic`, `--baud`.

## What's on screen, by priority
1. **NOW panel (top).** The current state in large text, the single thing the operator must do next,
   and only the buttons that are valid right now. The motor status shows ON / OFF / ON (dry run).
2. **Workflow track.** The 9 stages from Ready to Restart, with the current one highlighted.
3. **"NEEDED NOW" card.** The card that matters for the current state is outlined: vibration
   while drilling, inspection during review, interlocks before restart.
4. Live vibration: the KPIs, RMS/peak trend with trip markers, anomaly z-score with the trip
   line, and the raw waveform.
5. Tip inspection: the image, the four classes, UNKNOWN warning, confidence ("not provided"
   unless a calibrated model exists), who decided, and operator labelling.
6. Restart interlocks, system health, and the fault and event history.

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
