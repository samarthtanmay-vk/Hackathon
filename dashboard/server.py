#!/usr/bin/env python3
"""DrillSense dashboard server.

Bridges the GLYPH C3 (USB serial, JSON lines) to a responsive web dashboard that
works on a laptop and on a phone on the same Wi-Fi. Standard library only; the
`pyserial` package is needed only for a real board.

    # demo without hardware (everything is labelled SIMULATED in the UI)
    python dashboard/server.py --sim

    # real board (Windows: --serial COM5, Linux: /dev/ttyACM0)
    pip install pyserial
    python dashboard/server.py --serial COM5 --cam-url http://drillsense-cam.local

Then open http://localhost:8080 (or http://<laptop-ip>:8080 on the phone).

Optional phone push notifications (works with the screen locked): install the
free "ntfy" app, subscribe to a hard-to-guess topic, and start with
    --ntfy-topic drillsense-<something-random>
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import os
import pathlib
import queue
import random
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = pathlib.Path(__file__).resolve().parent
STATIC = HERE / "static"

# Commands the dashboard may send. "start" does not exist on purpose:
# only the physical button can start the motor.
ALLOWED_CMDS = {
    "stop", "arm_up", "arm_down", "replaced", "ack", "restart", "retry", "clear_fault",
    "label", "learn_baseline", "cancel_baseline", "clear_baseline", "raw_on", "raw_off", "status",
}
LABELS = {"NORMAL", "WORN_OUT", "BROKEN", "NO_BIT"}
SIM_ONLY_CMDS = {"sim_button_short", "sim_button_long", "sim_fault", "sim_sensor_fail", "sim_sensor_ok",
                 "sim_camera_outcome", "sim_camera_link"}


# --------------------------------------------------------------------------- hub
class Hub:
    """Keeps the latest device state and fans messages out to browser clients."""

    def __init__(self, log_dir: pathlib.Path, notifier: "Notifier"):
        self.lock = threading.Lock()
        self.clients: list[queue.Queue] = []
        self.tel: dict = {}
        self.feats: collections.deque = collections.deque(maxlen=240)
        self.events: collections.deque = collections.deque(maxlen=300)
        self.wave: collections.deque = collections.deque(maxlen=512)
        self.source = "none"
        self.link_ok = False
        self.last_rx = 0.0
        self.notifier = notifier
        self.log_dir = log_dir
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self._raw_file = None
        self._raw_cycle = None
        self._feat_writer = None
        self._open_feature_log()
        self._last_wave_push = 0.0
        self.cam_url: str | None = None
        self._last_image_id = None
        self._last_image_file = ""
        (self.log_dir / "images").mkdir(exist_ok=True)

    # ---- inspection images become a labelled dataset from your own rig
    def _save_image(self, tel: dict):
        img_id, cyc = tel.get("image_id"), tel.get("cycle")
        if not self.cam_url or not tel.get("has_image") or img_id == self._last_image_id:
            return
        self._last_image_id = img_id
        name = f"cycle{cyc:05d}_img{img_id:05d}_{time.strftime('%Y%m%d_%H%M%S')}.jpg"

        def _go():
            try:
                with urllib.request.urlopen(self.cam_url.rstrip("/") + "/latest.jpg", timeout=6) as r:
                    (self.log_dir / "images" / name).write_bytes(r.read())
                self._last_image_file = name
            except Exception:
                pass

        threading.Thread(target=_go, daemon=True).start()

    def _record_label(self, label: str, source: str):
        path = self.log_dir / "images" / "labels.csv"
        new = not path.exists()
        with open(path, "a", newline="") as fh:
            w = csv.writer(fh)
            if new:
                w.writerow(["host_time", "cycle", "image_id", "file", "label", "source", "vib_fault"])
            w.writerow([time.time(), self.tel.get("cycle"), self.tel.get("image_id"), self._last_image_file, label, source,
                        self.tel.get("fault")])

    # ---- logging (vibration data is preserved for offline analysis)
    def _open_feature_log(self):
        path = self.log_dir / f"features_{time.strftime('%Y%m%d')}.csv"
        new = not path.exists()
        self._feat_fh = open(path, "a", newline="")
        self._feat_writer = csv.writer(self._feat_fh)
        if new:
            self._feat_writer.writerow(["host_time", "cycle", "w", "fs", "mean", "rms", "peak", "p2p", "crest",
                                        "kurt", "grms", "dom", "bl", "bm", "bh", "z", "zf", "vib", "trip", "source"])

    def _log_raw(self, msg: dict):
        cyc = msg.get("cycle")
        if cyc != self._raw_cycle:
            if self._raw_file:
                self._raw_file.close()
            path = self.log_dir / f"raw_cycle_{cyc:05d}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            self._raw_file = open(path, "w", newline="")
            self._raw_file.write("t_us,ax_mg,ay_mg,az_mg,gx_ddps,gy_ddps,gz_ddps\n")
            self._raw_cycle = cyc
        d = msg.get("d", [])
        t0 = int(msg.get("t0", 0))
        fs = float(self.tel.get("fs") or 1000.0) or 1000.0
        step = 1e6 / fs
        for i in range(0, len(d) - 5, 6):
            self._raw_file.write(f"{int(t0 + (i // 6) * step)},{d[i]},{d[i+1]},{d[i+2]},{d[i+3]},{d[i+4]},{d[i+5]}\n")
        for i in range(0, len(d) - 5, 12):  # decimate x2 for the live waveform
            self.wave.append(round(math.sqrt(d[i] ** 2 + d[i + 1] ** 2 + d[i + 2] ** 2) / 1000.0, 4))

    def _log_event(self, msg: dict):
        with open(self.log_dir / "events.jsonl", "a") as fh:
            fh.write(json.dumps({"host_time": time.time(), "source": self.source, **msg}) + "\n")

    # ---- fan-out
    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=500)
        with self.lock:
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def broadcast(self, msg: dict):
        data = json.dumps(msg, separators=(",", ":"))
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "t": "snapshot", "source": self.source, "link_ok": self.link_ok, "tel": self.tel,
                "feats": list(self.feats), "events": list(self.events)[-100:], "wave": list(self.wave),
                "notify": self.notifier.describe(), "server_time": time.time(),
                "phone_url": getattr(self, "phone_url", ""),
            }

    def set_link(self, ok: bool, why: str = ""):
        if ok != self.link_ok:
            self.link_ok = ok
            self.broadcast({"t": "link", "ok": ok, "why": why, "source": self.source})

    # ---- device messages
    def on_device(self, msg: dict):
        kind = msg.get("t")
        self.last_rx = time.time()
        self.set_link(True)
        if kind == "tel":
            prev = self.tel.get("state")
            with self.lock:
                self.tel = msg
            if prev and prev != msg.get("state"):
                self.notifier.on_state(prev, msg)
            self._save_image(msg)
            self.broadcast(msg)
        elif kind == "feat":
            msg["host_time"] = time.time()
            with self.lock:
                self.feats.append(msg)
            self._feat_writer.writerow([time.time()] + [msg.get(k) for k in
                                       ("cycle", "w", "fs", "mean", "rms", "peak", "p2p", "crest", "kurt", "grms",
                                        "dom", "bl", "bm", "bh", "z", "zf", "vib", "trip")] + [self.source])
            self._feat_fh.flush()
            self.broadcast(msg)
        elif kind == "raw":
            self._log_raw(msg)
            now = time.time()
            if now - self._last_wave_push > 0.25:
                self._last_wave_push = now
                self.broadcast({"t": "wave", "d": list(self.wave)[-256:]})
        elif kind == "wave":  # simulator sends ready-made waveform
            self.wave.extend(msg.get("d", []))
            self.broadcast({"t": "wave", "d": list(self.wave)[-256:]})
        elif kind in ("evt", "announce", "boot", "ack"):
            msg["host_time"] = time.time()
            with self.lock:
                self.events.append(msg)
            self._log_event(msg)
            if kind == "evt" and msg.get("kind") == "FAULT":
                self.notifier.send("DrillSense: drilling stopped", f"Cycle {msg.get('cycle')}: {msg.get('detail')}", "urgent")
            if kind == "evt" and msg.get("kind") == "CAM_RESULT":
                self._record_label(str(msg.get("detail")), "camera_or_operator")
                self.notifier.send("DrillSense: inspection result", f"Cycle {msg.get('cycle')}: {msg.get('detail')}",
                                   "high" if msg.get("detail") != "NORMAL" else "default")
            self.broadcast(msg)


# --------------------------------------------------------------------------- notifications
class Notifier:
    """Phone push via ntfy (https://ntfy.sh, free app). Disabled unless a topic is given."""

    def __init__(self, server: str, topic: str | None):
        self.server = server.rstrip("/")
        self.topic = topic
        self.sent = 0
        self.last_error = ""

    def describe(self) -> dict:
        return {"enabled": bool(self.topic), "service": "ntfy" if self.topic else None, "sent": self.sent,
                "last_error": self.last_error}

    def on_state(self, prev: str, tel: dict):
        if tel.get("state") == "AWAIT_REPLACEMENT":
            self.send("DrillSense: CHANGE THE DRILL TIP", f"Result: {tel.get('label')}. Motor locked.", "high")
        elif tel.get("state") == "READY_TO_RESTART":
            self.send("DrillSense: ready to restart", "Confirm on the dashboard and press the button.", "default")

    def send(self, title: str, body: str, priority: str = "default"):
        if not self.topic:
            return

        def _go():
            try:
                req = urllib.request.Request(f"{self.server}/{self.topic}", data=body.encode(),
                                             headers={"Title": title, "Priority": priority, "Tags": "warning"})
                urllib.request.urlopen(req, timeout=5).read()
                self.sent += 1
                self.last_error = ""
            except Exception as exc:  # network problems must never affect the dashboard
                self.last_error = str(exc)[:120]

        threading.Thread(target=_go, daemon=True).start()


# --------------------------------------------------------------------------- live camera stream
class CameraStream:
    """Pulls the ESP32-CAM's MJPEG stream (one connection, which is all the camera
    allows) and fans the latest frame out to every browser."""

    def __init__(self, url: str | None):
        self.url = url
        self.cond = threading.Condition()
        self.frame: bytes | None = None
        self.seq = 0
        self.clients = 0
        self.last_client = 0.0
        self.fps = 0.0
        self.error = ""
        self._running = False

    def _ensure(self):
        if self.url and not self._running:
            self._running = True
            threading.Thread(target=self._pull, daemon=True).start()

    def _pull(self):
        while self.clients > 0 or time.time() - self.last_client < 10:
            try:
                with urllib.request.urlopen(self.url, timeout=8) as r:
                    self.error = ""
                    t0, n = time.time(), 0
                    while self.clients > 0 or time.time() - self.last_client < 10:
                        length = None
                        while True:  # part headers
                            line = r.readline()
                            if not line:
                                raise ConnectionError("stream ended")
                            line = line.strip()
                            if line.lower().startswith(b"content-length:"):
                                length = int(line.split(b":", 1)[1])
                            elif not line and length is not None:
                                break
                        data = r.read(length)
                        with self.cond:
                            self.frame, self.seq = data, self.seq + 1
                            self.cond.notify_all()
                        n += 1
                        if time.time() - t0 >= 2:
                            self.fps, t0, n = n / (time.time() - t0), time.time(), 0
            except Exception as exc:
                self.error = str(exc)[:120]
                self.fps = 0.0
                time.sleep(2)
        self._running = False

    def serve(self, handler) -> None:
        self.clients += 1
        self.last_client = time.time()
        self._ensure()
        boundary = b"dsframe"
        handler.send_response(200)
        handler.send_header("Content-Type", "multipart/x-mixed-replace; boundary=dsframe")
        handler.send_header("Cache-Control", "no-store")
        handler.end_headers()
        last = -1
        try:
            while True:
                with self.cond:
                    self.cond.wait_for(lambda: self.seq != last, timeout=5)
                    frame, last = self.frame, self.seq
                if frame is None:
                    continue
                handler.wfile.write(b"--" + boundary + b"\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                                    str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                handler.wfile.flush()
                self.last_client = time.time()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            self.clients -= 1
            self.last_client = time.time()


# --------------------------------------------------------------------------- serial source
class SerialSource:
    name = "serial"

    def __init__(self, hub: Hub, port: str, baud: int):
        try:
            import serial  # type: ignore
        except ImportError:
            sys.exit("pyserial is not installed: run `pip install pyserial`, or start with --sim")
        self.serial_mod = serial
        self.hub, self.port, self.baud = hub, port, baud
        self.ser = None
        self.wlock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                self.ser = self.serial_mod.Serial(self.port, self.baud, timeout=0.5)
                self.hub.broadcast({"t": "notice", "text": f"Connected to {self.port}"})
                buf = b""
                while True:
                    chunk = self.ser.read(4096)
                    if not chunk:
                        if time.time() - self.hub.last_rx > 2.0:
                            self.hub.set_link(False, "no data from controller")
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        line = line.strip()
                        if not line.startswith(b"{"):
                            continue  # boot log or partial line
                        try:
                            self.hub.on_device(json.loads(line))
                        except (ValueError, UnicodeDecodeError):
                            pass
            except Exception as exc:
                self.hub.set_link(False, f"serial: {exc}")
                self.ser = None
                time.sleep(2)

    def send(self, obj: dict) -> bool:
        with self.wlock:
            if not self.ser:
                return False
            try:
                self.ser.write((json.dumps(obj, separators=(",", ":")) + "\n").encode())  # firmware parser expects no spaces
                return True
            except Exception:
                return False


# --------------------------------------------------------------------------- simulator
class SimSource:
    """Software stand-in for the GLYPH C3 + ESP32-CAM. Mirrors the firmware's state
    machine and message format so the dashboard can be developed and demoed without
    hardware. Every message it produces is marked SIMULATED in the UI."""

    name = "sim"

    def __init__(self, hub: Hub):
        self.hub = hub
        self.lock = threading.Lock()
        self.state = "SELF_TEST"
        self.since = time.time()
        self.cycle = 0
        self.fault = "NONE"
        self.label = "UNKNOWN"
        self.source_code = 0
        self.vib = "UNCALIBRATED"
        self.motor = False
        self.tip_verified = self.camera_home = self.arm_down = self.stop_confirmed = self.retry_needed = False
        self.dash_ok_at = self.btn_ok_at = 0.0
        self.attempt = 0
        self.reject = ""
        self.sensor_ok = True
        self.cam_link = True
        self.cam_phase = "IDLE"
        self.image_id = 0
        self.has_image = False
        self.next_outcome = "WORN_OUT"
        self.fault_injected = False
        self.baseline = True
        self.learning = False
        self.w = 0
        self.run_started = 0.0
        self.consecutive = 0
        self.wear = 0.0
        self.pending_timer: tuple[float, str] | None = None
        # camera motion model (orbit ring + focus servo), same conventions as the ESP32-CAM firmware
        self.orbit = 90.0          # +90 = park/home, 0 = inspection position
        self.focus = 90.0          # focus servo angle
        self.target = 90.0
        self.focus_target = 90.0
        self.moving = False
        self.motion_plan: list = []  # queued steps: ("orbit", deg) / ("focus", deg) / ("wait", s) / ("done", what)
        self.motion_wait_until = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    # The real rig: 28BYJ-48 half-step at 2 ms/step through a 5:1 ring = ~8.8 deg/s.
    # The simulator runs it 3x faster so a demo doesn't drag; the UI says so.
    ORBIT_DEG_PER_S = 8.8 * 3
    FOCUS_DEG_PER_S = 180.0

    def _plan_inspection(self, what):
        self.motion_plan = [("orbit", 0), ("wait", 0.3)]
        for d in range(60, 121, 10):   # focus sweep, keep the sharpest (simulated best = 90)
            self.motion_plan += [("focus", d), ("wait", 0.15)]
        self.motion_plan += [("focus", 90), ("wait", 0.3), ("done", what)]

    def _plan_home(self):
        self.motion_plan = [("focus", 90), ("orbit", 90), ("done", "home")]

    def _motion_step(self, dt):
        if self.focus != self.focus_target:
            step = self.FOCUS_DEG_PER_S * dt
            self.focus = self.focus_target if abs(self.focus_target - self.focus) <= step else \
                self.focus + math.copysign(step, self.focus_target - self.focus)
        if self.orbit != self.target:
            step = self.ORBIT_DEG_PER_S * dt
            self.orbit = self.target if abs(self.target - self.orbit) <= step else \
                self.orbit + math.copysign(step, self.target - self.orbit)
        busy = self.orbit != self.target or self.focus != self.focus_target or time.time() < self.motion_wait_until
        self.moving = self.orbit != self.target or self.focus != self.focus_target
        if busy or not self.motion_plan:
            return
        kind, val = self.motion_plan.pop(0)
        if kind == "orbit":
            self.target = float(val)
            if self.state in ("INSPECTING", "VERIFYING"):
                self.cam_phase = "WAIT_POSITION"
        elif kind == "focus":
            self.focus_target = float(val)
            self.cam_phase = "WAIT_CAPTURE" if self.state in ("INSPECTING", "VERIFYING") else self.cam_phase
        elif kind == "wait":
            self.motion_wait_until = time.time() + val
        elif kind == "done":
            self.pending_timer = (time.time(), val)

    # ---- helpers
    def _evt(self, kind, detail=""):
        self.hub.on_device({"t": "evt", "ms": int(time.time() * 1000) % 10 ** 9, "cycle": self.cycle, "kind": kind,
                            "detail": detail, "state": self.state})

    def _announce(self, key, text):
        self.hub.on_device({"t": "announce", "key": key, "text": text})

    def _enter(self, s):
        self.state, self.since, self.reject = s, time.time(), ""
        self._evt("STATE", s)

    def _start_cycle(self):
        self.cycle += 1
        self.fault, self.label, self.source_code = "NONE", "UNKNOWN", 0
        self.tip_verified = self.camera_home = self.arm_down = self.stop_confirmed = self.retry_needed = False
        self.dash_ok_at = self.btn_ok_at = 0.0
        self.fault_injected = False
        self.consecutive, self.wear = 0, 0.0
        self.run_started = time.time()
        self._enter("RUNNING")
        self._evt("CYCLE_START")

    def _trip(self, fault, detail):
        self.fault = fault
        self._evt("CYCLE_END", fault)
        self._evt("FAULT", f"{fault}/{detail}")
        self._announce("DRILLING_STOP", "Drilling stop")
        self._enter("FAULT_LOCKOUT" if fault == "SENSOR" else "SPINDOWN")

    def _request_inspection(self, verify):
        self.retry_needed = False
        self.attempt += 1
        self._enter("VERIFYING" if verify else "INSPECTING")
        self._evt("INSPECTION_REQUEST", "verify" if verify else "fault")
        self.cam_phase = "WAIT_POSITION"
        self.pending_timer = None
        self._plan_inspection("verify" if verify else "fault")

    def _camera_result(self, label, source, verify):
        self.label, self.source_code = label, source
        self.cam_phase = "IDLE"
        self._evt("CAM_RESULT" if label != "FAILED" else "CAM_FAILED", label)
        if label in ("UNKNOWN", "FAILED"):
            self.label = "UNKNOWN"
            if self.attempt <= 1:
                self._request_inspection(verify)
                return
            self.retry_needed = True
            self._announce("RETRY", "Inspection unclear. Please retry")
            self._enter("AWAIT_REPLACEMENT" if verify else "RESULT_REVIEW")
            self.retry_needed = True
            return
        if label == "NORMAL":
            if verify:
                self.tip_verified = True
                self._enter("RETURN_HOME")
                self._plan_home()
            else:
                self._announce("HEALTHY", "Drill tip looks normal")
                self._enter("RESULT_REVIEW")
            return
        self._announce("CHANGE_TIP", "Change the drill tip")
        self._enter("AWAIT_REPLACEMENT")

    # ---- inputs (same rules as firmware/glyph_c3/.../core/state_machine.cpp)
    def handle(self, cmd: str, arg: str | None = None) -> dict:
        with self.lock:
            before = self.state
            s = self.state
            if cmd == "sim_button_short":
                if s == "IDLE":
                    if self.sensor_ok:
                        self._start_cycle()
                    else:
                        self.reject = "Start refused: vibration sensor not healthy"
                elif s == "RUNNING":
                    self.fault = "OPERATOR_STOP"
                    self._evt("CYCLE_END", "OPERATOR_STOP")
                    self._enter("IDLE")
                elif s == "READY_TO_RESTART":
                    self.btn_ok_at = time.time()
                    self._try_restart()
                else:
                    self.reject = "Motor locked: finish the inspection workflow first"
                self._evt("BUTTON_SHORT", self.reject)
            elif cmd == "sim_button_long":
                self._evt("BUTTON_LONG")
                mapping = {"AWAIT_ARM_UP": "arm_up", "AWAIT_REPLACEMENT": "replaced", "AWAIT_ARM_DOWN": "arm_down",
                           "FAULT_LOCKOUT": "clear_fault", "RETURN_HOME": "retry"}
                if s == "RESULT_REVIEW":
                    self._dash("retry" if self.retry_needed else "ack", None)
                elif s in mapping:
                    self._dash(mapping[s], None)
            elif cmd == "sim_fault":
                self.fault_injected = True
            elif cmd == "sim_sensor_fail":
                self.sensor_ok = False
                if s == "RUNNING":
                    self._trip("SENSOR", "SENSOR_FAULT")
            elif cmd == "sim_sensor_ok":
                self.sensor_ok = True
            elif cmd == "sim_camera_outcome":
                if arg in LABELS | {"UNKNOWN", "FAILED"}:
                    self.next_outcome = arg
            elif cmd == "sim_camera_link":
                self.cam_link = not self.cam_link
            else:
                self._dash(cmd, arg)
            return {"t": "ack", "cmd": cmd, "ok": 1, "from": before, "to": self.state, "reject": self.reject}

    def _try_restart(self):
        now = time.time()
        d_ok = now - self.dash_ok_at <= 30
        b_ok = now - self.btn_ok_at <= 30
        if not self.sensor_ok:
            self.reject = "Restart refused: vibration sensor not healthy"
        elif d_ok and b_ok:
            self._start_cycle()
        else:
            self.reject = "Dashboard confirmed: now press the physical button" if d_ok else \
                "Button pressed: now confirm on the dashboard"

    def _dash(self, cmd, arg):
        s = self.state
        if cmd == "stop" and s == "RUNNING":
            self.fault = "OPERATOR_STOP"
            self._evt("CYCLE_END", "OPERATOR_STOP")
            self._enter("IDLE")
        elif cmd == "arm_up" and s == "AWAIT_ARM_UP":
            self.attempt = 0
            self._request_inspection(False)
        elif cmd == "ack" and s == "RESULT_REVIEW" and not self.retry_needed:
            self.tip_verified = True
            self._enter("RETURN_HOME")
            self._plan_home()
        elif cmd == "retry" and s == "RESULT_REVIEW" and self.retry_needed:
            self.attempt = 0
            self._request_inspection(False)
        elif cmd in ("replaced", "retry") and s in ("AWAIT_REPLACEMENT", "RESULT_REVIEW"):
            self.attempt = 0
            self._request_inspection(True)
        elif cmd == "retry" and s == "RETURN_HOME":
            self._plan_home()
        elif cmd == "label" and arg in LABELS and self.retry_needed and s in ("RESULT_REVIEW", "AWAIT_REPLACEMENT"):
            self.attempt = 99
            self._camera_result(arg, 4, s == "AWAIT_REPLACEMENT")
        elif cmd == "label" and arg in LABELS and s == "RESULT_REVIEW":
            self.attempt = 99
            self._camera_result(arg, 4, False)
        elif cmd == "arm_down" and s == "AWAIT_ARM_DOWN":
            self.arm_down = True
            self._announce("READY", "Ready to restart")
            self._enter("READY_TO_RESTART")
        elif cmd == "restart":
            if s == "READY_TO_RESTART":
                self.dash_ok_at = time.time()
                self._try_restart()
            else:
                self.reject = "Dashboard cannot start the motor: press the physical button"
        elif cmd == "clear_fault" and s == "FAULT_LOCKOUT":
            if not self.sensor_ok:
                self.reject = "Cannot clear: vibration sensor still failing"
            else:
                self.attempt = 0
                self._enter("AWAIT_ARM_UP" if self.cycle else "IDLE")
        elif cmd == "learn_baseline":
            self.learning = True
            self._evt("BASELINE_LEARNING", "next cycles are treated as healthy")
        elif cmd == "cancel_baseline":
            self.learning = False
        elif cmd == "clear_baseline":
            self.baseline = False
            self._evt("BASELINE_CLEARED")
        elif cmd in ALLOWED_CMDS:
            self.reject = f"'{cmd}' not valid in {s}"

    # ---- simulation loop
    def _tel(self):
        now = time.time()
        prompts = {
            "SELF_TEST": "Wait: running self-test",
            "IDLE": "Press the START button to drill" if self.sensor_ok else "Vibration sensor not ready: check MPU6050 wiring",
            "RUNNING": "Drilling: monitoring vibration",
            "SPINDOWN": "Motor stopped: wait for the spindle to stop",
            "AWAIT_ARM_UP": "Lift the arm to the camera, then confirm (dashboard or hold button 2 s)",
            "INSPECTING": "Inspecting the tip: keep clear",
            "RESULT_REVIEW": "Result unclear: retry inspection, label it from the image, or replace the tip"
            if self.retry_needed else "Tip looks NORMAL: acknowledge to continue, or replace it anyway",
            "AWAIT_REPLACEMENT": "CHANGE THE DRILL TIP, then confirm replacement",
            "VERIFYING": "Verifying the new tip: keep clear",
            "RETURN_HOME": "Returning camera home (retry if it fails)",
            "AWAIT_ARM_DOWN": "Lower the arm to the drilling position, then confirm",
            "READY_TO_RESTART": "READY TO RESTART: confirm on dashboard AND press the button",
            "FAULT_LOCKOUT": "FAULT: fix the cause, then clear the fault",
        }
        self.hub.on_device({
            "t": "tel", "ms": int(now * 1000) % 10 ** 9, "fw": "sim", "state": self.state,
            "since_ms": int((now - self.since) * 1000), "prompt": prompts.get(self.state, ""), "cycle": self.cycle,
            "motor_cmd": int(self.state == "RUNNING"), "relay_driven": 0, "relay_enabled": 0, "fault": self.fault,
            "vib": self.vib if self.sensor_ok else "SENSOR_FAULT", "sensor_ok": int(self.sensor_ok), "mpu_who": 0x68,
            "fs": 1000.0 if self.sensor_ok else 0, "fifo_ovf": 0, "i2c_err": 0, "cam_link": int(self.cam_link),
            "cam_flags": 1 | 2 | 4 | 8, "cam_phase": self.cam_phase, "cam_crc_err": 0, "cam_resends": 0, "cam_fail": 0,
            "motion": 0, "angle": round(self.orbit, 1), "focus": round(self.focus, 1), "target": round(self.target),
            "moving": int(self.moving), "motion_mask": 3, "pose_age_ms": 0, "sim_speed": 3, "label": self.label, "source": self.source_code, "conf": 255,
            "image_id": self.image_id, "has_image": int(self.has_image), "quality": 0, "sharp": 180, "bright": 120,
            "diff": 300, "tip_verified": int(self.tip_verified), "camera_home": int(self.camera_home),
            "arm_down": int(self.arm_down), "dash_ok": int(now - self.dash_ok_at <= 30),
            "btn_ok": int(now - self.btn_ok_at <= 30), "stop_confirmed": int(self.stop_confirmed),
            "retry_needed": int(self.retry_needed), "attempt": self.attempt, "baseline": int(self.baseline),
            "learning": int(self.learning), "learn_windows": 0, "reset": "POWERON", "reject": self.reject,
            "speaker_enabled": 0, "speech_clips": 0,
        })

    def _features(self):
        now = time.time()
        running = self.state == "RUNNING"
        spinning = running or (self.state == "SPINDOWN" and now - self.since < 0.6)
        base = 0.085 if spinning else 0.006
        if running and self.fault_injected:
            base *= 2.6
        rms = max(0.002, random.gauss(base, base * 0.06))
        peak = rms * random.uniform(2.6, 3.2) * (1.6 if self.fault_injected and running else 1)
        z = (rms - 0.085) / 0.006 if running and self.baseline else 0.0
        warm = running and now - self.run_started < 1.5
        trip = False
        if running and not warm:
            self.consecutive = self.consecutive + 1 if abs(z) >= 6 else 0
            self.vib = ("POSSIBLE_DAMAGE" if self.fault_injected else "ABNORMAL") if abs(z) >= 6 else \
                ("NORMAL" if self.baseline else "UNCALIBRATED")
            trip = self.consecutive >= 3
        elif running:
            self.vib = "WARMUP"
        self.w += 1
        self.hub.on_device({
            "t": "feat", "ms": int(now * 1000) % 10 ** 9, "cycle": self.cycle, "w": self.w, "active": int(running),
            "fs": 1000.0, "mean": 1.0, "rms": round(rms, 4), "peak": round(peak, 4), "p2p": round(peak * 1.9, 4),
            "crest": round(peak / rms, 2), "kurt": round(random.uniform(2.6, 3.4) * (2.2 if self.fault_injected and running else 1), 2),
            "grms": round(rms * 40, 2), "dom": round(random.gauss(47 if spinning else 0, 1.5), 1),
            "bl": 0.62, "bm": 0.25, "bh": 0.13, "z": round(z, 2), "zf": "rms", "vib": self.vib, "trip": int(trip),
        })
        # waveform: 128 samples of |a| (g), decimated
        wave = [round(1.0 + rms * 1.41 * math.sin(2 * math.pi * 47 * (i * 0.002 + now)) + random.gauss(0, rms * 0.3), 4)
                for i in range(128)]
        self.hub.on_device({"t": "wave", "d": wave})
        if trip:
            self._trip("VIBRATION", self.vib)
        if self.state == "SPINDOWN" and rms < 0.03 and now - self.since > 0.8:
            self.stop_confirmed = True
            self.attempt = 0
            self._enter("AWAIT_ARM_UP")

    def _timers(self):
        if not self.pending_timer or time.time() < self.pending_timer[0]:
            return
        _, what = self.pending_timer
        self.pending_timer = None
        if what == "home":
            if self.state == "RETURN_HOME":
                self.camera_home = True
                self._evt("CAM_HOME_DONE")
                self._enter("AWAIT_ARM_DOWN")
            return
        verify = what == "verify"
        if self.state not in ("INSPECTING", "VERIFYING"):
            return
        if not self.cam_link:
            self.cam_phase = "IDLE"
            self._camera_result("FAILED", 0, verify)
            return
        self.image_id += 1
        self.has_image = True
        self._evt("IMAGE_CAPTURED", f"image {self.image_id}")
        outcome = "NORMAL" if verify and self.next_outcome != "UNKNOWN" else self.next_outcome
        self.sim_image_label = outcome
        self._camera_result(outcome, 1 if outcome in ("NORMAL", "NO_BIT") else 3, verify)

    def _run(self):
        time.sleep(0.5)
        self.hub.on_device({"t": "boot", "fw": "sim", "reset": "POWERON", "mpu": 1, "mpu_who": 0x68, "camera": 1,
                            "pending": 0, "relay_enabled": 0, "speaker_enabled": 0, "button_held": 0})
        with self.lock:
            self._enter("IDLE")
        last_feat = last_tel = 0.0
        while True:
            now = time.time()
            with self.lock:
                if now - last_feat >= 0.256:
                    last_feat = now
                    if self.sensor_ok:
                        self._features()
                self._motion_step(0.02)
                self._timers()
                if now - last_tel >= (0.1 if self.moving else 0.2):
                    last_tel = now
                    self._tel()
            time.sleep(0.02)

    def send(self, obj: dict) -> bool:
        ack = self.handle(obj.get("cmd", ""), obj.get("label"))
        self.hub.on_device(ack)
        with self.lock:
            self._tel()
        return True


def sim_image_svg(label: str, image_id: int) -> bytes:
    """Clearly-marked synthetic inspection image for the simulator."""
    tip = {
        "NORMAL": '<polygon points="160,60 185,150 135,150" fill="#c9ced6"/><rect x="135" y="150" width="50" height="70" fill="#9aa3ae"/>',
        "WORN_OUT": '<path d="M150,80 Q160,70 170,80 L185,150 L135,150 Z" fill="#b7a58a"/><rect x="135" y="150" width="50" height="70" fill="#9aa3ae"/>',
        "BROKEN": '<polygon points="140,120 175,110 185,150 135,150" fill="#c9ced6"/><path d="M140,120 L152,112 L160,121 L168,108 L175,110" stroke="#dc3c3d" stroke-width="3" fill="none"/><rect x="135" y="150" width="50" height="70" fill="#9aa3ae"/>',
        "NO_BIT": '<rect x="135" y="185" width="50" height="35" fill="#6b7280"/>',
    }.get(label, '<circle cx="160" cy="130" r="40" fill="#555" opacity=".4"/>')
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 320 240" width="640" height="480">
<rect width="320" height="240" fill="#16181c"/>
<circle cx="160" cy="130" r="95" fill="#20242b"/>{tip}
<text x="10" y="20" fill="#fbb315" font-family="monospace" font-size="13">SIMULATED IMAGE #{image_id}</text>
<text x="10" y="232" fill="#9c9c9c" font-family="monospace" font-size="11">scenario: {label}</text></svg>'''
    return svg.encode()


# --------------------------------------------------------------------------- HTTP
def make_handler(hub: Hub, device, cam_url: str | None, sim: bool, stream: "CameraStream | None" = None):
    class Handler(BaseHTTPRequestHandler):
        server_version = "DrillSense/0.1"

        def log_message(self, fmt, *args):  # quiet
            pass

        def _send(self, code, body: bytes, ctype: str, extra: dict | None = None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj).encode(), "application/json")

        def _proxy_cam(self, path: str, method: str = "GET"):
            if sim:
                label = getattr(device, "sim_image_label", "NONE")
                return self._send(200, sim_image_svg(label, device.image_id), "image/svg+xml")
            if not cam_url:
                return self._json({"error": "no --cam-url given: the camera image is not available"}, 404)
            try:
                req = urllib.request.Request(cam_url.rstrip("/") + path, method=method)
                with urllib.request.urlopen(req, timeout=6) as r:
                    return self._send(r.status, r.read(), r.headers.get("Content-Type", "application/octet-stream"))
            except (urllib.error.URLError, socket.timeout, OSError) as exc:
                return self._json({"error": f"camera unreachable: {exc}"}, 502)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                html = (STATIC / "index.html").read_text(encoding="utf-8")
                html = html.replace("<!--THREE_JS-->", '<script src="/vendor/three.min.js"></script>', 1)
                html = html.replace("<!--RIG3D_JS-->", '<script src="/rig3d.js"></script>', 1)
                return self._send(200, html.encode("utf-8"), "text/html; charset=utf-8")
            if path == "/api/snapshot":
                return self._json(hub.snapshot())
            if path == "/api/image":
                return self._proxy_cam("/latest.jpg")
            if path == "/api/preview":
                return self._proxy_cam("/preview.jpg")
            if path == "/events":
                return self._sse()
            if path == "/api/stream":
                if sim or not stream or not stream.url:
                    return self._json({"error": "no live stream: start with --cam-url (camera on Wi-Fi)"}, 404)
                return stream.serve(self)
            if path == "/api/stream_status":
                return self._json({"available": bool(stream and stream.url) and not sim, "fps": round(stream.fps, 1) if stream else 0,
                                   "error": stream.error if stream else "", "clients": stream.clients if stream else 0})
            if path == "/vendor/three.min.js":
                return self._send(200, (STATIC / "vendor" / "three.min.js").read_bytes(), "application/javascript",
                                  {"Cache-Control": "max-age=86400"})
            if path == "/rig3d.js":
                return self._send(200, (STATIC / "rig3d.js").read_bytes(), "application/javascript")
            return self._send(404, b"not found", "text/plain")

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            length = min(int(self.headers.get("Content-Length") or 0), 4096)
            try:
                body = json.loads(self.rfile.read(length) or b"{}")
            except ValueError:
                return self._json({"ok": False, "error": "bad json"}, 400)
            if path == "/api/cmd":
                cmd = str(body.get("cmd", ""))
                allowed = ALLOWED_CMDS | (SIM_ONLY_CMDS if sim else set())
                if cmd not in allowed:
                    return self._json({"ok": False, "error": f"command '{cmd}' not allowed"}, 400)
                msg = {"cmd": cmd}
                if cmd in ("label", "sim_camera_outcome"):
                    label = str(body.get("label", ""))
                    if label not in LABELS | {"UNKNOWN", "FAILED"}:
                        return self._json({"ok": False, "error": "bad label"}, 400)
                    msg["label"] = label
                ok = device.send(msg)
                hub.on_device({"t": "evt", "kind": "DASHBOARD_CMD", "detail": cmd + (f":{msg.get('label')}" if 'label' in msg else ""),
                               "cycle": hub.tel.get("cycle"), "state": hub.tel.get("state")})
                return self._json({"ok": ok}, 200 if ok else 503)
            if path == "/api/ref":
                kind = str(body.get("type", ""))
                if kind not in ("good", "empty", "clear"):
                    return self._json({"ok": False, "error": "type must be good|empty|clear"}, 400)
                if sim:
                    hub.on_device({"t": "evt", "kind": "REFERENCE_SAVED", "detail": kind, "cycle": hub.tel.get("cycle"),
                                   "state": hub.tel.get("state")})
                    return self._json({"ok": True, "simulated": True})
                return self._proxy_cam(f"/ref?type={kind}")
            return self._json({"ok": False, "error": "not found"}, 404)

        def _sse(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            q = hub.subscribe()
            try:
                self.wfile.write(f"data: {json.dumps(hub.snapshot())}\n\n".encode())
                self.wfile.flush()
                while True:
                    try:
                        data = q.get(timeout=10)
                        self.wfile.write(f"data: {data}\n\n".encode())
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                hub.unsubscribe(q)

    return Handler


def lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def main(argv=None):
    ap = argparse.ArgumentParser(description="DrillSense dashboard server")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--serial", help="GLYPH C3 USB serial port, e.g. COM5 or /dev/ttyACM0")
    src.add_argument("--sim", action="store_true", help="run the built-in simulator (no hardware)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--cam-url", default=os.environ.get("DS_CAM_URL"), help="ESP32-CAM base URL, e.g. http://192.168.1.50")
    ap.add_argument("--cam-stream-url", default=os.environ.get("DS_CAM_STREAM_URL"),
                    help="MJPEG stream URL (default: <cam-url host>:81/stream)")
    ap.add_argument("--host", default="0.0.0.0", help="0.0.0.0 lets phones on the same Wi-Fi connect")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--log-dir", default=str(HERE / "logs"))
    ap.add_argument("--ntfy-topic", default=os.environ.get("DS_NTFY_TOPIC"))
    ap.add_argument("--ntfy-server", default=os.environ.get("DS_NTFY_SERVER", "https://ntfy.sh"))
    a = ap.parse_args(argv)

    notifier = Notifier(a.ntfy_server, a.ntfy_topic)
    hub = Hub(pathlib.Path(a.log_dir), notifier)
    if a.sim:
        hub.source = "sim"
        device = SimSource(hub)
    else:
        hub.source = "serial"
        device = SerialSource(hub, a.serial, a.baud)
        hub.cam_url = a.cam_url

    stream_url = a.cam_stream_url
    if not stream_url and a.cam_url:
        from urllib.parse import urlparse
        u = urlparse(a.cam_url)
        stream_url = f"{u.scheme or 'http'}://{u.hostname}:81/stream"
    stream = CameraStream(None if a.sim else stream_url)
    httpd = ThreadingHTTPServer((a.host, a.port), make_handler(hub, device, a.cam_url, a.sim, stream))
    httpd.daemon_threads = True
    hub.phone_url = f"http://{lan_ip()}:{a.port}"
    print(f"DrillSense dashboard ({'SIMULATOR' if a.sim else a.serial}) on http://localhost:{a.port}  "
          f"phone: http://{lan_ip()}:{a.port}")
    print(f"logs: {hub.log_dir}   push: {'ntfy topic ' + a.ntfy_topic if a.ntfy_topic else 'off'}")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
