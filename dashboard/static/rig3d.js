// DrillSense live 3D rig view (three.js r128, UMD build: window.THREE).
// Driven only by telemetry: the motor spins when motor_cmd is on, the bit shakes with
// the measured RMS, the arm lifts for inspection, the camera rides the orbit ring to
// the reported angle and the focus servo horn follows the reported focus angle.
// A second view renders what the ESP32-CAM sees, used when no real stream is available.
"use strict";
(function () {
  const T = window.THREE;
  if (!T) { window.Rig3D = null; return; }

  const LED = { BOOT: 0xffffff, SELF_TEST: 0xffffff, IDLE: 0x0aac23, RUNNING: 0x338ced, SPINDOWN: 0xdc3c3d,
    AWAIT_ARM_UP: 0xfbb315, RESULT_REVIEW: 0xfbb315, AWAIT_REPLACEMENT: 0xfbb315, AWAIT_ARM_DOWN: 0xfbb315,
    INSPECTING: 0x00c8d4, VERIFYING: 0x00c8d4, RETURN_HOME: 0x00c8d4, READY_TO_RESTART: 0x0aac23, FAULT_LOCKOUT: 0xdc3c3d };
  const BLINK = { SPINDOWN: 200, AWAIT_ARM_UP: 1000, RESULT_REVIEW: 1000, AWAIT_REPLACEMENT: 1000, AWAIT_ARM_DOWN: 1000, READY_TO_RESTART: 500 };
  const LIFTED = new Set(["INSPECTING", "RESULT_REVIEW", "AWAIT_REPLACEMENT", "VERIFYING", "RETURN_HOME", "AWAIT_ARM_DOWN"]);

  const MOBILE = (window.matchMedia && matchMedia("(pointer: coarse)").matches) || window.innerWidth < 760;
  const THEMES = {
    dark:  { clear: 0x0b0d11, fog: 0x0b0d11, floor: 0x101318, grid1: 0x22303f, grid2: 0x161c24, hemi: 0.55 },
    light: { clear: 0xe8edf3, fog: 0xe8edf3, floor: 0xdfe5ec, grid1: 0xb9c3cf, grid2: 0xcdd5df, hemi: 0.9 },
  };
  // critically / under-damped spring: realistic settle for servo, arm and stepper
  const spring = (st, key, target, w, zeta, dt) => {
    const v = (st[key + "V"] || 0), x = st[key];
    const acc = w * w * (target - x) - 2 * zeta * w * v;
    st[key + "V"] = v + acc * dt; st[key] = x + st[key + "V"] * dt;
  };
  const RING_R = 1.75, CAM_Y = 1.05;          // orbit ring radius and camera height
  const TIP_DRILL = 0.02, TIP_LIFT = CAM_Y;   // bit tip height: in the work / at the camera

  const mat = (c, o = {}) => new T.MeshStandardMaterial(Object.assign({ color: c, roughness: 0.55, metalness: 0.1 }, o));
  const box = (w, h, d, m) => new T.Mesh(new T.BoxGeometry(w, h, d), m);
  const cyl = (rt, rb, h, m, seg = 32) => new T.Mesh(new T.CylinderGeometry(rt, rb, h, seg), m);
  const shadow = (o) => { o.traverse((c) => { if (c.isMesh) { c.castShadow = true; c.receiveShadow = true; } }); return o; };

  function buildScene() {
    const scene = new T.Scene();
    scene.fog = new T.Fog(0x0b0d11, 9, 22);
    const hemi = new T.HemisphereLight(0x9cc8ff, 0x101216, 0.55); scene.add(hemi);
    const key = new T.DirectionalLight(0xffffff, 1.0);
    key.position.set(4, 8, 5); key.castShadow = true;
    key.shadow.mapSize.set(MOBILE ? 512 : 1024, MOBILE ? 512 : 1024); key.shadow.radius = 3;
    Object.assign(key.shadow.camera, { left: -5, right: 5, top: 5, bottom: -5, near: 1, far: 20 });
    scene.add(key);
    const rim = new T.DirectionalLight(0x338ced, 0.6); rim.position.set(-6, 3, -4); scene.add(rim);

    const floor = new T.Mesh(new T.CircleGeometry(12, 64), mat(0x101318, { roughness: 0.95 }));
    floor.rotation.x = -Math.PI / 2; floor.position.y = -0.62; floor.receiveShadow = true; scene.add(floor);
    let grid = new T.GridHelper(24, 48, 0x22303f, 0x161c24); grid.position.y = -0.615; scene.add(grid);

    // acrylic base plate + work block
    const plate = box(6.2, 0.1, 5.2, mat(0xbfe3ff, { transparent: true, opacity: 0.28, roughness: 0.1, metalness: 0 }));
    plate.position.y = -0.55; scene.add(shadow(plate));
    const block = box(1.3, 0.5, 1.3, mat(0x8a6a48, { roughness: 0.85 }));
    block.position.y = -0.25; scene.add(shadow(block));

    // tower + sliding arm
    const tower = box(0.5, 4.4, 0.5, mat(0x2a2e37)); tower.position.set(0, 1.65, -2.1); scene.add(shadow(tower));
    const arm = new T.Group(); scene.add(arm);
    const beam = box(0.42, 0.22, 2.3, mat(0x1b1e24, { metalness: 0.3 })); beam.position.set(0, 0, -1.05); arm.add(beam);
    const collar = box(0.7, 0.42, 0.7, mat(0x1b1e24, { metalness: 0.3 })); collar.position.set(0, 0, -2.1); arm.add(collar);
    const shell = cyl(0.42, 0.42, 0.95, mat(0xf2c230, { roughness: 0.45 })); shell.position.y = -0.1; arm.add(shell);  // yellow BO motor
    const mpu = box(0.32, 0.06, 0.24, mat(0x2266aa)); mpu.position.set(0.3, 0.42, 0.1); arm.add(mpu);
    const spin = new T.Group(); spin.position.y = -0.58; arm.add(spin);
    const holder = cyl(0.14, 0.14, 0.32, mat(0x9aa3ae, { metalness: 0.7, roughness: 0.3 })); holder.position.y = -0.16; spin.add(holder);
    const flat = box(0.05, 0.3, 0.3, mat(0xdc3c3d)); flat.position.set(0.15, -0.16, 0); spin.add(flat);  // shows rotation
    const bitMat = mat(0xc9ced6, { metalness: 0.85, roughness: 0.22 });
    const shank = cyl(0.07, 0.07, 0.42, bitMat); shank.position.y = -0.5; spin.add(shank);
    const tip = new T.Mesh(new T.ConeGeometry(0.11, 0.26, 4), bitMat); tip.rotation.x = Math.PI; tip.position.y = -0.84; spin.add(tip);
    const head = cyl(0.17, 0.12, 0.08, bitMat); head.position.y = -0.31; spin.add(head);
    // spinning blur disc: real bits look like a translucent cone/disc at speed
    const blurMat = new T.MeshBasicMaterial({ color: 0xdfe6ee, transparent: true, opacity: 0, depthWrite: false });
    const blur = new T.Mesh(new T.CylinderGeometry(0.16, 0.05, 0.7, 24, 1, true), blurMat); blur.position.y = -0.62; arm.add(blur);
    shadow(arm); blur.castShadow = false;
    const ARM_TO_TIP = 0.58 + 0.97;  // arm origin to bit tip

    // orbit ring on posts, camera carriage, focus servo
    const ring = new T.Mesh(new T.TorusGeometry(RING_R, 0.07, 14, 96), mat(0x23262d, { metalness: 0.4 }));
    ring.rotation.x = Math.PI / 2; ring.position.y = CAM_Y - 0.25; scene.add(shadow(ring));
    for (const a of [0.6, 2.6, 4.6]) { const p = cyl(0.06, 0.06, CAM_Y + 0.25, mat(0x23262d)); p.position.set(Math.cos(a) * RING_R, (CAM_Y - 0.5) / 2 - 0.25, Math.sin(a) * RING_R); scene.add(p); }
    const sweep = new T.Mesh(new T.TorusGeometry(RING_R, 0.075, 8, 64, Math.PI), new T.MeshBasicMaterial({ color: 0x338ced, transparent: true, opacity: 0.35 }));
    sweep.rotation.x = Math.PI / 2; sweep.rotation.z = -Math.PI / 2; sweep.position.y = CAM_Y - 0.24; scene.add(sweep);

    const camRig = new T.Group(); scene.add(camRig);
    const post = box(0.14, 0.5, 0.14, mat(0x23262d)); post.position.y = -0.25; camRig.add(post);
    const pcb = box(0.5, 0.42, 0.08, mat(0x1d5fa8, { roughness: 0.4 })); camRig.add(pcb);
    const lens = cyl(0.09, 0.09, 0.16, mat(0x111111, { metalness: 0.6, roughness: 0.2 })); lens.rotation.x = Math.PI / 2; lens.position.z = 0.1; camRig.add(lens);
    const glass = new T.Mesh(new T.CircleGeometry(0.06, 24), mat(0x2a6fff, { emissive: 0x0b2a66, metalness: 1, roughness: 0 })); glass.position.z = 0.181; camRig.add(glass);
    const flash = new T.Mesh(new T.CircleGeometry(0.04, 16), new T.MeshBasicMaterial({ color: 0xffffff })); flash.position.set(0.17, -0.12, 0.041); camRig.add(flash);
    const servo = box(0.22, 0.16, 0.3, mat(0x15171b)); servo.position.set(-0.36, -0.05, -0.02); camRig.add(servo);
    const horn = box(0.04, 0.03, 0.22, mat(0xf2f2f2)); horn.position.set(-0.36, 0.05, 0); camRig.add(horn);
    const fovMat = new T.MeshBasicMaterial({ color: 0x338ced, transparent: true, opacity: 0.09, depthWrite: false, side: T.DoubleSide });
    const fov = new T.Mesh(new T.ConeGeometry(0.42, 1, 32, 1, true), fovMat); camRig.add(fov);
    const flashLight = new T.PointLight(0xffffff, 0, 3); flashLight.position.set(0, 0, 0.3); camRig.add(flashLight);
    shadow(camRig);

    // DrillSense control box with RGB status LED
    const ctl = new T.Group(); ctl.position.set(2.35, -0.2, 1.4); scene.add(ctl);
    ctl.add(shadow(box(1.3, 0.62, 0.95, mat(0x15171b, { roughness: 0.7 }))));
    const ledMat = new T.MeshStandardMaterial({ color: 0x222222, emissive: 0x0aac23, emissiveIntensity: 1.6 });
    const led = new T.Mesh(new T.SphereGeometry(0.08, 20, 20), ledMat); led.position.set(-0.35, 0.33, 0.25); ctl.add(led);
    const ledLight = new T.PointLight(0x0aac23, 0.9, 2.2); ledLight.position.set(-0.35, 0.5, 0.25); ctl.add(ledLight);
    const btn = cyl(0.09, 0.09, 0.06, mat(0xdc3c3d)); btn.position.set(0.3, 0.33, 0.2); ctl.add(btn);
    const spk = cyl(0.16, 0.16, 0.02, mat(0x2a2e37)); spk.position.set(0.0, 0.32, -0.2); ctl.add(spk);

    // fault shock rings and drilling chips
    const shocks = [];
    for (let i = 0; i < 3; i++) {
      const r = new T.Mesh(new T.RingGeometry(0.3, 0.34, 48), new T.MeshBasicMaterial({ color: 0xdc3c3d, transparent: true, opacity: 0, side: T.DoubleSide, depthWrite: false }));
      r.rotation.x = -Math.PI / 2; r.position.y = 0.01; scene.add(r); shocks.push(r);
    }
    const N = 90, chipGeo = new T.BufferGeometry(), chipPos = new Float32Array(N * 3), chipVel = new Float32Array(N * 3), chipLife = new Float32Array(N);
    chipGeo.setAttribute("position", new T.BufferAttribute(chipPos, 3));
    const chips = new T.Points(chipGeo, new T.PointsMaterial({ color: 0xd9b48a, size: 0.05, transparent: true, opacity: 0.9 }));
    scene.add(chips);

    return { scene, hemi, floor, getGrid: () => grid, setGrid: (g) => { scene.remove(grid); grid = g; scene.add(g); }, blur, blurMat, arm, spin, tip, head, shank, bitMat, camRig, horn, fov, fovMat, flash, flashLight, led, ledMat, ledLight, shell, shocks, chips, chipPos, chipVel, chipLife, N, ARM_TO_TIP, btn };
  }

  function makeRenderer(el) {
    const r = new T.WebGLRenderer({ antialias: !MOBILE || (window.devicePixelRatio || 1) < 2, alpha: false, powerPreference: "high-performance" });
    r.setPixelRatio(Math.min(window.devicePixelRatio || 1, MOBILE ? 1.5 : 2));
    r.toneMapping = T.ACESFilmicToneMapping; r.toneMappingExposure = 1.15;
    r.shadowMap.enabled = true; r.shadowMap.type = T.PCFSoftShadowMap;
    r.outputEncoding = T.sRGBEncoding;
    r.setClearColor(0x0b0d11);
    el.appendChild(r.domElement);
    return r;
  }

  const Rig3D = {
    init(mainEl, camEl) {
      try {
        this.s = buildScene();
        this.r = makeRenderer(mainEl);
        this.view = new T.PerspectiveCamera(38, 1, 0.1, 60);
        this.orbit = { yaw: 0.75, pitch: 0.42, dist: 8.2, auto: true, lastUser: 0 };
        this.mainEl = mainEl;
        this.camEl = camEl;
        if (camEl) {
          this.r2 = makeRenderer(camEl);
          this.camView = new T.PerspectiveCamera(42, 4 / 3, 0.05, 30);
        }
        this.st = { tel: {}, rms: 0, dom: 30, spinV: 0, armY: TIP_DRILL + this.s.ARM_TO_TIP, angle: 90, angleV: 0, focus: 90, shake: 0, shockT: -9, lastState: "", phase: 0 };
        this.visible = true;
        if ("IntersectionObserver" in window) new IntersectionObserver((es) => { this.visible = es.some((e) => e.isIntersecting); }).observe(mainEl);
        this.frameN = 0;
        this.bindControls(mainEl);
        const ro = new ResizeObserver(() => this.resize()); ro.observe(mainEl); if (camEl) ro.observe(camEl);
        this.resize();
        this.clock = new T.Clock();
        let last = 0;
        const loop = (ts) => {
          requestAnimationFrame(loop);
          if (document.hidden) return;
          if (MOBILE && ts - last < 30) return;          // ~30 fps on phones: smooth, cool and battery friendly
          last = ts; this.frame();
        };
        requestAnimationFrame(loop);
        return true;
      } catch (e) { console.warn("3D view disabled:", e); return false; }
    },
    setCamViewVisible(v) { this.camVisible = v; },
    setTheme(name) {
      const th = THEMES[name] || THEMES.dark, s = this.s; if (!s) return;
      for (const r of [this.r, this.r2]) if (r) r.setClearColor(th.clear);
      s.scene.fog.color.setHex(th.fog); s.floor.material.color.setHex(th.floor); s.hemi.intensity = th.hemi;
      const g = new T.GridHelper(24, 48, th.grid1, th.grid2); g.position.y = -0.615; s.setGrid(g);
    },
    resize() {
      const w = this.mainEl.clientWidth, h = this.mainEl.clientHeight;
      if (w && h) { this.r.setSize(w, h); this.view.aspect = w / h; this.view.updateProjectionMatrix(); }
      if (this.r2) { const w2 = this.camEl.clientWidth, h2 = this.camEl.clientHeight; if (w2 && h2) { this.r2.setSize(w2, h2); this.camView.aspect = w2 / h2; this.camView.updateProjectionMatrix(); } }
    },
    bindControls(el) {
      let drag = null;
      const o = this.orbit;
      el.addEventListener("pointerdown", (e) => { drag = { x: e.clientX, y: e.clientY, yaw: o.yaw, pitch: o.pitch }; el.setPointerCapture(e.pointerId); o.auto = false; o.lastUser = performance.now(); });
      el.addEventListener("pointermove", (e) => { if (!drag) return; o.yaw = drag.yaw - (e.clientX - drag.x) * 0.008; o.pitch = Math.max(0.08, Math.min(1.35, drag.pitch + (e.clientY - drag.y) * 0.006)); o.lastUser = performance.now(); });
      el.addEventListener("pointerup", () => { drag = null; });
      el.addEventListener("wheel", (e) => { e.preventDefault(); o.dist = Math.max(4.5, Math.min(14, o.dist * (1 + Math.sign(e.deltaY) * 0.08))); o.lastUser = performance.now(); }, { passive: false });
      el.addEventListener("dblclick", () => { Object.assign(o, { yaw: 0.75, pitch: 0.42, dist: 8.2, auto: true }); });
    },
    update(tel, feat) {
      this.st.tel = tel || {};
      if (feat && feat.rms != null) this.st.rms = feat.rms;
      if (feat && feat.dom) this.st.dom = feat.dom;
      if (tel && tel.state !== this.st.lastState) {
        if (tel.state === "SPINDOWN" || tel.state === "FAULT_LOCKOUT") this.st.shockT = this.clock ? this.clock.elapsedTime : 0;
        this.st.lastState = tel.state;
      }
    },
    frame() {
      const s = this.s, st = this.st, t = st.tel, dt = Math.min(this.clock.getDelta(), 0.05), now = this.clock.elapsedTime;
      const ease = (cur, tgt, k) => cur + (tgt - cur) * (1 - Math.exp(-k * dt));
      const reduce = window.matchMedia && matchMedia("(prefers-reduced-motion: reduce)").matches;

      // spindle: spin up / coast down (inertia), shake with the measured vibration
      const on = !!t.motor_cmd;
      // DC motor: torque falls with speed on spin-up (fast start, slow approach); coast-down is friction-limited
      const VMAX = 34;
      if (on) st.spinV += (VMAX - st.spinV) * 3.2 * dt;
      else st.spinV = Math.max(0, st.spinV - (0.9 + st.spinV * 0.55) * dt);
      s.spin.rotation.y -= st.spinV * dt;
      const speed = st.spinV / VMAX;
      s.blurMat.opacity = Math.max(0, (speed - 0.35)) * 0.32;
      s.blur.rotation.y += st.spinV * dt * 0.5;
      // vibration: smooth multi-tone shake at a rate tied to the measured frequency, size from measured RMS
      st.phase += dt * (6 + Math.min(st.dom || 30, 120) * 0.12) * (0.4 + speed);
      const amp = reduce ? 0 : Math.min(0.05, (st.rms || 0) * 0.3) * Math.min(1, 0.15 + speed);
      const ph = st.phase;
      const jx = amp * (Math.sin(ph * 6.1) * 0.6 + Math.sin(ph * 13.7 + 1.3) * 0.3 + Math.sin(ph * 29.3) * 0.1);
      const jz = amp * (Math.cos(ph * 5.3 + 0.7) * 0.6 + Math.sin(ph * 17.9) * 0.3 + Math.cos(ph * 31.1) * 0.1);
      s.arm.rotation.z = jx * 0.6; s.arm.rotation.x = jz * 0.6;

      // arm lifts the bit to camera height for inspection
      const tipY = LIFTED.has(t.state) ? TIP_LIFT : TIP_DRILL;
      spring(st, "armY", tipY + s.ARM_TO_TIP, 3.2, 0.82, dt);
      s.arm.position.set(jx, st.armY, jz);

      // tip condition shown on the model
      const lab = t.label;
      const showDamage = (t.state === "AWAIT_REPLACEMENT" || t.state === "RESULT_REVIEW") && !t.tip_verified;
      s.tip.visible = !(showDamage && (lab === "BROKEN" || lab === "NO_BIT"));
      s.shank.visible = s.head.visible = !(showDamage && lab === "NO_BIT");
      s.bitMat.color.set(showDamage && lab === "WORN_OUT" ? 0xa8946f : 0xc9ced6);

      // camera on the orbit ring (+90 = park by the camera wall, 0 = +X)
      if (t.angle != null) {
        const err = +t.angle - st.angle, VM = 40, AM = 120;              // deg/s, deg/s^2 (display only)
        const want = Math.sign(err) * Math.min(VM, Math.sqrt(2 * AM * Math.abs(err)));
        st.angleV += Math.max(-AM * dt, Math.min(AM * dt, want - st.angleV));
        st.angle += st.angleV * dt;
        if (Math.abs(err) < 0.05 && Math.abs(st.angleV) < 1) { st.angle = +t.angle; st.angleV = 0; }
      }
      if (t.focus != null) spring(st, "focus", +t.focus, 16, 0.38, dt);
      const stepJudder = Math.abs(st.angleV) > 1 && !reduce ? Math.sin(now * 260) * 0.004 : 0;
      const a = st.angle * Math.PI / 180;
      s.camRig.position.set(Math.cos(a) * RING_R, CAM_Y + stepJudder, -Math.sin(a) * RING_R);
      s.camRig.lookAt(0, CAM_Y, 0);
      s.horn.rotation.y = (st.focus - 90) * Math.PI / 180;
      const bitTipWorld = st.armY - s.ARM_TO_TIP;
      const fovLen = RING_R - 0.15;
      s.fov.scale.set(1, fovLen, 1);
      s.fov.rotation.x = -Math.PI / 2;
      s.fov.position.set(0, 0, 0.18 + fovLen / 2);
      const inspecting = t.state === "INSPECTING" || t.state === "VERIFYING";
      s.fovMat.opacity = ease(s.fovMat.opacity, inspecting ? 0.2 : 0.06, 4);
      const flashOn = inspecting && t.cam_phase === "WAIT_CAPTURE";
      const strobe = flashOn ? ((now % 1.2) < 0.08 || ((now % 1.2) > 0.16 && (now % 1.2) < 0.22) ? 2.2 : 0.15) : 0;
      s.flashLight.intensity = ease(s.flashLight.intensity, strobe, 30);
      s.flash.material.color.setScalar(0.4 + Math.min(1, s.flashLight.intensity));

      // status LED (same colours and blink rates as the firmware)
      const col = LED[t.state] ?? 0x888888, per = BLINK[t.state];
      const lit = !per || (performance.now() % per) < per / 2;
      s.ledMat.emissive.setHex(col); s.ledMat.emissiveIntensity = lit ? 1.8 : 0.08;
      s.ledLight.color.setHex(col); s.ledLight.intensity = lit ? 0.9 : 0;
      s.btn.position.y = t.btn_ok ? 0.31 : 0.33;

      // shock rings after a trip
      const since = now - st.shockT;
      s.shocks.forEach((r, i) => {
        const k = since - i * 0.25;
        if (k > 0 && k < 1.6 && !reduce) { const sc = 1 + k * 4; r.scale.set(sc, sc, sc); r.material.opacity = 0.7 * (1 - k / 1.6); r.position.y = 0.02; }
        else r.material.opacity = 0;
      });

      // chips fly while the spinning bit is in the work
      const cutting = on && st.spinV > 8 && bitTipWorld < 0.2;
      for (let i = 0; i < s.N; i++) {
        if (s.chipLife[i] <= 0) {
          if (cutting && Math.random() < 0.25) {
            const th = Math.random() * Math.PI * 2, sp = 0.8 + Math.random() * 1.2, tg = 1.4 + Math.random() * 1.2;
            s.chipPos.set([Math.cos(th) * 0.12, 0.03, Math.sin(th) * 0.12], i * 3);
            // radial + tangential (spin direction) throw, like real swarf
            s.chipVel.set([Math.cos(th) * sp + Math.sin(th) * tg, 0.8 + Math.random() * 1.4, Math.sin(th) * sp - Math.cos(th) * tg], i * 3);
            s.chipLife[i] = 0.6 + Math.random() * 0.5;
          } else { s.chipPos[i * 3 + 1] = -10; continue; }
        }
        s.chipLife[i] -= dt;
        s.chipVel[i * 3 + 1] -= 9.8 * 0.7 * dt;
        s.chipVel[i * 3] *= (1 - 0.8 * dt); s.chipVel[i * 3 + 2] *= (1 - 0.8 * dt);   // air drag
        for (let k = 0; k < 3; k++) s.chipPos[i * 3 + k] += s.chipVel[i * 3 + k] * dt;
        if (s.chipPos[i * 3 + 1] < 0) { s.chipPos[i * 3 + 1] = 0.005; s.chipVel[i * 3] *= 0.5; s.chipVel[i * 3 + 2] *= 0.5; s.chipVel[i * 3 + 1] = 0; }
      }
      s.chips.geometry.attributes.position.needsUpdate = true;

      // viewer camera: slow auto-orbit until the user drags, resumes after 8 s
      const o = this.orbit;
      if (!o.auto && performance.now() - o.lastUser > 8000) o.auto = true;
      if (o.auto && !reduce) o.yaw += dt * 0.12;
      const ty = 0.7;
      this.view.position.set(Math.sin(o.yaw) * Math.cos(o.pitch) * o.dist, ty + Math.sin(o.pitch) * o.dist, Math.cos(o.yaw) * Math.cos(o.pitch) * o.dist);
      this.view.lookAt(0, ty, 0);
      if (this.visible) this.r.render(s.scene, this.view);

      // what the ESP32-CAM sees (simulated view)
      this.frameN++;
      if (this.r2 && this.camVisible && (!MOBILE || this.frameN % 2 === 0)) {
        const p = new T.Vector3(); s.camRig.getWorldPosition(p);
        const dir = new T.Vector3(-p.x, 0, -p.z).normalize();
        this.camView.position.copy(p).addScaledVector(dir, 0.2);
        this.camView.lookAt(0, CAM_Y - 0.05, 0);
        this.camView.fov = 30 + (st.focus - 90) * 0.12;  // the focus servo nudges the framing
        this.camView.updateProjectionMatrix();
        s.fov.visible = false; s.camRig.visible = false;
        this.r2.render(s.scene, this.camView);
        s.fov.visible = true; s.camRig.visible = true;
      }
    },
  };
  window.Rig3D = Rig3D;
})();
