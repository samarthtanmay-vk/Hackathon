// In-browser DrillSense simulator. Used only by the standalone build
// (tools/build_standalone_dashboard.py), so the dashboard can be opened as a single
// HTML file or shared link with no Python server. It mirrors SimSource in
// dashboard/server.py and the firmware state machine rules. Everything it produces
// is SIMULATED.
"use strict";
(function () {
  const LABELS = ["NORMAL", "WORN_OUT", "BROKEN", "NO_BIT"];
  const PROMPTS = (s) => ({
    SELF_TEST: "Wait: running self-test",
    IDLE: s.sensorOk ? "Press the START button to drill" : "Vibration sensor not ready: check MPU6050 wiring",
    RUNNING: "Drilling: monitoring vibration",
    SPINDOWN: "Motor stopped: wait for the spindle to stop",
    AWAIT_ARM_UP: "Lift the arm to the camera, then confirm (dashboard or hold button 2 s)",
    INSPECTING: "Inspecting the tip: keep clear",
    RESULT_REVIEW: s.retryNeeded ? "Result unclear: retry inspection, label it from the image, or replace the tip"
                                 : "Tip looks NORMAL: acknowledge to continue, or replace it anyway",
    AWAIT_REPLACEMENT: "CHANGE THE DRILL TIP, then confirm replacement",
    VERIFYING: "Verifying the new tip: keep clear",
    RETURN_HOME: "Returning camera home (retry if it fails)",
    AWAIT_ARM_DOWN: "Lower the arm to the drilling position, then confirm",
    READY_TO_RESTART: "READY TO RESTART: confirm on dashboard AND press the button",
    FAULT_LOCKOUT: "FAULT: fix the cause, then clear the fault",
  }[s.state] || "");
  const gauss = (m, sd) => { let u = 0, v = 0; while (!u) u = Math.random(); while (!v) v = Math.random();
    return m + sd * Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
  const now = () => Date.now() / 1000;
  const ORBIT_DEG_PER_S = 8.8 * 3, FOCUS_DEG_PER_S = 180;

  class Sim {
    constructor(emit) {
      this.emit = emit;
      Object.assign(this, {
        state: "SELF_TEST", since: now(), cycle: 0, fault: "NONE", label: "UNKNOWN", sourceCode: 0, vib: "UNCALIBRATED",
        tipVerified: false, cameraHome: false, armDown: false, stopConfirmed: false, retryNeeded: false,
        dashOkAt: 0, btnOkAt: 0, attempt: 0, reject: "", sensorOk: true, camLink: true, camPhase: "IDLE",
        imageId: 0, hasImage: false, nextOutcome: "WORN_OUT", faultInjected: false, baseline: true, learning: false,
        w: 0, runStarted: 0, consecutive: 0, pending: null, imageLabel: "NONE",
        orbit: 90, focus: 90, target: 90, focusTarget: 90, moving: false, plan: [], waitUntil: 0,
      });
      this.events = [];
      setTimeout(() => {
        this.emit({ t: "boot", fw: "sim", reset: "POWERON", mpu: 1, mpu_who: 0x68, camera: 1, pending: 0, relay_enabled: 0, speaker_enabled: 0, host_time: now() });
        this.enter("IDLE");
      }, 400);
      let lastFeat = 0, lastTel = 0, last = now();
      setInterval(() => {
        const t = now(), dt = t - last; last = t;
        if (t - lastFeat >= 0.256) { lastFeat = t; if (this.sensorOk) this.features(); }
        this.motionStep(dt);
        this.timers();
        if (t - lastTel >= (this.moving ? 0.1 : 0.2)) { lastTel = t; this.tel(); }
      }, 20);
    }
    evt(kind, detail = "") { this.emit({ t: "evt", cycle: this.cycle, kind, detail, state: this.state, host_time: now() }); }
    announce(key, text) { this.emit({ t: "announce", key, text, host_time: now() }); }
    enter(s) { this.state = s; this.since = now(); this.reject = ""; this.evt("STATE", s); }
    startCycle() {
      this.cycle++;
      Object.assign(this, { fault: "NONE", label: "UNKNOWN", sourceCode: 0, tipVerified: false, cameraHome: false, armDown: false,
        stopConfirmed: false, retryNeeded: false, dashOkAt: 0, btnOkAt: 0, faultInjected: false, consecutive: 0, runStarted: now() });
      this.enter("RUNNING"); this.evt("CYCLE_START");
    }
    trip(fault, detail) {
      this.fault = fault; this.evt("CYCLE_END", fault); this.evt("FAULT", `${fault}/${detail}`);
      this.announce("DRILLING_STOP", "Drilling stop");
      this.enter(fault === "SENSOR" ? "FAULT_LOCKOUT" : "SPINDOWN");
    }
    planInspection(what) {
      this.plan = [["orbit", 0], ["wait", 0.3]];
      for (let d = 60; d <= 120; d += 10) this.plan.push(["focus", d], ["wait", 0.15]);
      this.plan.push(["focus", 90], ["wait", 0.3], ["done", what]);
    }
    planHome() { this.plan = [["focus", 90], ["orbit", 90], ["done", "home"]]; }
    requestInspection(verify) {
      this.retryNeeded = false; this.attempt++;
      this.enter(verify ? "VERIFYING" : "INSPECTING");
      this.evt("INSPECTION_REQUEST", verify ? "verify" : "fault");
      this.camPhase = "WAIT_POSITION"; this.pending = null;
      this.planInspection(verify ? "verify" : "fault");
    }
    cameraResult(label, source, verify) {
      this.label = label; this.sourceCode = source; this.camPhase = "IDLE";
      this.evt(label !== "FAILED" ? "CAM_RESULT" : "CAM_FAILED", label);
      if (label === "UNKNOWN" || label === "FAILED") {
        this.label = "UNKNOWN";
        if (this.attempt <= 1) { this.requestInspection(verify); return; }
        this.retryNeeded = true; this.announce("RETRY", "Inspection unclear. Please retry");
        this.enter(verify ? "AWAIT_REPLACEMENT" : "RESULT_REVIEW"); this.retryNeeded = true; return;
      }
      if (label === "NORMAL") {
        if (verify) { this.tipVerified = true; this.enter("RETURN_HOME"); this.planHome(); }
        else { this.announce("HEALTHY", "Drill tip looks normal"); this.enter("RESULT_REVIEW"); }
        return;
      }
      this.announce("CHANGE_TIP", "Change the drill tip"); this.enter("AWAIT_REPLACEMENT");
    }
    tryRestart() {
      const t = now(), d = t - this.dashOkAt <= 30, b = t - this.btnOkAt <= 30;
      if (!this.sensorOk) this.reject = "Restart refused: vibration sensor not healthy";
      else if (d && b) this.startCycle();
      else this.reject = d ? "Dashboard confirmed: now press the physical button" : "Button pressed: now confirm on the dashboard";
    }
    handle(cmd, arg) {
      const before = this.state, s = this.state;
      if (cmd === "sim_button_short") {
        if (s === "IDLE") { if (this.sensorOk) this.startCycle(); else this.reject = "Start refused: vibration sensor not healthy"; }
        else if (s === "RUNNING") { this.fault = "OPERATOR_STOP"; this.evt("CYCLE_END", "OPERATOR_STOP"); this.enter("IDLE"); }
        else if (s === "READY_TO_RESTART") { this.btnOkAt = now(); this.tryRestart(); }
        else this.reject = "Motor locked: finish the inspection workflow first";
        this.evt("BUTTON_SHORT", this.reject);
      } else if (cmd === "sim_button_long") {
        this.evt("BUTTON_LONG");
        const map = { AWAIT_ARM_UP: "arm_up", AWAIT_REPLACEMENT: "replaced", AWAIT_ARM_DOWN: "arm_down", FAULT_LOCKOUT: "clear_fault", RETURN_HOME: "retry" };
        if (s === "RESULT_REVIEW") this.dash(this.retryNeeded ? "retry" : "ack");
        else if (map[s]) this.dash(map[s]);
      } else if (cmd === "sim_fault") this.faultInjected = true;
      else if (cmd === "sim_sensor_fail") { this.sensorOk = false; if (s === "RUNNING") this.trip("SENSOR", "SENSOR_FAULT"); }
      else if (cmd === "sim_sensor_ok") this.sensorOk = true;
      else if (cmd === "sim_camera_outcome") { if ([...LABELS, "UNKNOWN", "FAILED"].includes(arg)) this.nextOutcome = arg; }
      else if (cmd === "sim_camera_link") this.camLink = !this.camLink;
      else this.dash(cmd, arg);
      this.emit({ t: "ack", cmd, ok: 1, from: before, to: this.state, reject: this.reject, host_time: now() });
      this.tel();
    }
    dash(cmd, arg) {
      const s = this.state;
      if (cmd === "stop" && s === "RUNNING") { this.fault = "OPERATOR_STOP"; this.evt("CYCLE_END", "OPERATOR_STOP"); this.enter("IDLE"); }
      else if (cmd === "arm_up" && s === "AWAIT_ARM_UP") { this.attempt = 0; this.requestInspection(false); }
      else if (cmd === "ack" && s === "RESULT_REVIEW" && !this.retryNeeded) { this.tipVerified = true; this.enter("RETURN_HOME"); this.planHome(); }
      else if (cmd === "retry" && s === "RESULT_REVIEW" && this.retryNeeded) { this.attempt = 0; this.requestInspection(false); }
      else if ((cmd === "replaced" || cmd === "retry") && (s === "AWAIT_REPLACEMENT" || s === "RESULT_REVIEW")) { this.attempt = 0; this.requestInspection(true); }
      else if (cmd === "retry" && s === "RETURN_HOME") this.planHome();
      else if (cmd === "label" && LABELS.includes(arg) && (s === "RESULT_REVIEW" || (s === "AWAIT_REPLACEMENT" && this.retryNeeded))) {
        this.attempt = 99; this.cameraResult(arg, 4, s === "AWAIT_REPLACEMENT");
      } else if (cmd === "arm_down" && s === "AWAIT_ARM_DOWN") { this.armDown = true; this.announce("READY", "Ready to restart"); this.enter("READY_TO_RESTART"); }
      else if (cmd === "restart") {
        if (s === "READY_TO_RESTART") { this.dashOkAt = now(); this.tryRestart(); }
        else this.reject = "Dashboard cannot start the motor: press the physical button";
      } else if (cmd === "clear_fault" && s === "FAULT_LOCKOUT") {
        if (!this.sensorOk) this.reject = "Cannot clear: vibration sensor still failing";
        else { this.attempt = 0; this.enter(this.cycle ? "AWAIT_ARM_UP" : "IDLE"); }
      } else if (cmd === "learn_baseline") { this.learning = true; this.evt("BASELINE_LEARNING", "next cycles are treated as healthy"); }
      else if (cmd === "cancel_baseline") this.learning = false;
      else this.reject = `'${cmd}' not valid in ${s}`;
    }
    motionStep(dt) {
      const approach = (cur, tgt, rate) => Math.abs(tgt - cur) <= rate * dt ? tgt : cur + Math.sign(tgt - cur) * rate * dt;
      this.focus = approach(this.focus, this.focusTarget, FOCUS_DEG_PER_S);
      this.orbit = approach(this.orbit, this.target, ORBIT_DEG_PER_S);
      this.moving = this.orbit !== this.target || this.focus !== this.focusTarget;
      if (this.moving || now() < this.waitUntil || !this.plan.length) return;
      const [kind, val] = this.plan.shift();
      if (kind === "orbit") { this.target = val; if (this.state === "INSPECTING" || this.state === "VERIFYING") this.camPhase = "WAIT_POSITION"; }
      else if (kind === "focus") { this.focusTarget = val; if (this.state === "INSPECTING" || this.state === "VERIFYING") this.camPhase = "WAIT_CAPTURE"; }
      else if (kind === "wait") this.waitUntil = now() + val;
      else if (kind === "done") this.pending = val;
    }
    timers() {
      if (!this.pending) return;
      const what = this.pending; this.pending = null;
      if (what === "home") {
        if (this.state === "RETURN_HOME") { this.cameraHome = true; this.evt("CAM_HOME_DONE"); this.enter("AWAIT_ARM_DOWN"); }
        return;
      }
      const verify = what === "verify";
      if (this.state !== "INSPECTING" && this.state !== "VERIFYING") return;
      if (!this.camLink) { this.camPhase = "IDLE"; this.cameraResult("FAILED", 0, verify); return; }
      this.imageId++; this.hasImage = true; this.evt("IMAGE_CAPTURED", `image ${this.imageId}`);
      const outcome = verify && this.nextOutcome !== "UNKNOWN" ? "NORMAL" : this.nextOutcome;
      this.imageLabel = outcome;
      this.cameraResult(outcome, (outcome === "NORMAL" || outcome === "NO_BIT") ? 1 : 3, verify);
    }
    features() {
      const t = now(), running = this.state === "RUNNING";
      const spinning = running || (this.state === "SPINDOWN" && t - this.since < 0.6);
      let base = spinning ? 0.085 : 0.006;
      if (running && this.faultInjected) base *= 2.6;
      const rms = Math.max(0.002, gauss(base, base * 0.06));
      const peak = rms * (2.6 + Math.random() * 0.6) * (this.faultInjected && running ? 1.6 : 1);
      const z = running && this.baseline ? (rms - 0.085) / 0.006 : 0;
      const warm = running && t - this.runStarted < 1.5;
      let trip = false;
      if (running && !warm) {
        this.consecutive = Math.abs(z) >= 6 ? this.consecutive + 1 : 0;
        this.vib = Math.abs(z) >= 6 ? (this.faultInjected ? "POSSIBLE_DAMAGE" : "ABNORMAL") : (this.baseline ? "NORMAL" : "UNCALIBRATED");
        trip = this.consecutive >= 3;
      } else if (running) this.vib = "WARMUP";
      this.w++;
      this.emit({ t: "feat", cycle: this.cycle, w: this.w, active: +running, fs: 1000, mean: 1, rms: +rms.toFixed(4), peak: +peak.toFixed(4),
        p2p: +(peak * 1.9).toFixed(4), crest: +(peak / rms).toFixed(2), kurt: +((2.6 + Math.random() * 0.8) * (this.faultInjected && running ? 2.2 : 1)).toFixed(2),
        grms: +(rms * 40).toFixed(2), dom: +gauss(spinning ? 47 : 0, 1.5).toFixed(1), bl: 0.62, bm: 0.25, bh: 0.13, z: +z.toFixed(2), zf: "rms",
        vib: this.vib, trip: +trip, host_time: t });
      const wave = [];
      for (let i = 0; i < 128; i++) wave.push(+(1 + rms * 1.41 * Math.sin(2 * Math.PI * 47 * (i * 0.002 + t)) + gauss(0, rms * 0.3)).toFixed(4));
      this.emit({ t: "wave", d: wave });
      if (trip) this.trip("VIBRATION", this.vib);
      if (this.state === "SPINDOWN" && rms < 0.03 && t - this.since > 0.8) { this.stopConfirmed = true; this.attempt = 0; this.enter("AWAIT_ARM_UP"); }
    }
    tel() {
      const t = now();
      this.emit({ t: "tel", fw: "sim", state: this.state, since_ms: Math.round((t - this.since) * 1000), prompt: PROMPTS(this), cycle: this.cycle,
        motor_cmd: +(this.state === "RUNNING"), relay_driven: 0, relay_enabled: 0, fault: this.fault, vib: this.sensorOk ? this.vib : "SENSOR_FAULT",
        sensor_ok: +this.sensorOk, mpu_who: 0x68, fs: this.sensorOk ? 1000 : 0, fifo_ovf: 0, i2c_err: 0, cam_link: +this.camLink,
        cam_flags: 1 | 2 | 4 | 8, cam_phase: this.camPhase, cam_crc_err: 0, cam_resends: 0, cam_fail: 0, motion: 0,
        angle: +this.orbit.toFixed(1), focus: +this.focus.toFixed(1), target: Math.round(this.target), moving: +this.moving, motion_mask: 3,
        pose_age_ms: 0, sim_speed: 3, label: this.label, source: this.sourceCode, conf: 255, image_id: this.imageId, has_image: +this.hasImage,
        quality: 0, sharp: 180, bright: 120, diff: 300, tip_verified: +this.tipVerified, camera_home: +this.cameraHome, arm_down: +this.armDown,
        dash_ok: +(t - this.dashOkAt <= 30), btn_ok: +(t - this.btnOkAt <= 30), stop_confirmed: +this.stopConfirmed,
        retry_needed: +this.retryNeeded, attempt: this.attempt, baseline: +this.baseline, learning: +this.learning, learn_windows: 0,
        reset: "POWERON", reject: this.reject, speaker_enabled: 0, speech_clips: 0 });
    }
    imageSvg() {
      const tips = {
        NORMAL: '<polygon points="160,60 185,150 135,150" fill="#c9ced6"/><rect x="135" y="150" width="50" height="70" fill="#9aa3ae"/>',
        WORN_OUT: '<path d="M150,80 Q160,70 170,80 L185,150 L135,150 Z" fill="#b7a58a"/><rect x="135" y="150" width="50" height="70" fill="#9aa3ae"/>',
        BROKEN: '<polygon points="140,120 175,110 185,150 135,150" fill="#c9ced6"/><path d="M140,120 L152,112 L160,121 L168,108 L175,110" stroke="#dc3c3d" stroke-width="3" fill="none"/><rect x="135" y="150" width="50" height="70" fill="#9aa3ae"/>',
        NO_BIT: '<rect x="135" y="185" width="50" height="35" fill="#6b7280"/>',
      };
      const svg = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 320 240" width="640" height="480"><rect width="320" height="240" fill="#16181c"/><circle cx="160" cy="130" r="95" fill="#20242b"/>${tips[this.imageLabel] || ""}<text x="10" y="20" fill="#fbb315" font-family="monospace" font-size="13">SIMULATED IMAGE #${this.imageId}</text><text x="10" y="232" fill="#9c9c9c" font-family="monospace" font-size="11">scenario: ${this.imageLabel}</text></svg>`;
      return "data:image/svg+xml;charset=utf-8," + encodeURIComponent(svg);
    }
  }

  window.DSStandalone = {
    start(onMsg) {
      this.sim = new Sim((m) => onMsg(m));
      onMsg({ t: "snapshot", source: "sim", link_ok: true, tel: {}, feats: [], events: [], wave: [], notify: { enabled: false } });
    },
    cmd(c, extra) { this.sim.handle(c, extra && extra.label); return { ok: true }; },
    image() { return this.sim.imageSvg(); },
  };
})();
