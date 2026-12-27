"use strict";
(() => {
  const S = DATA.series;
  const N = S.t.length;
  const META = DATA.meta;
  const V = META.vehicle;
  const PAD = META.pad;
  const css = getComputedStyle(document.documentElement);
  const C = {
    bg: css.getPropertyValue("--bg").trim(),
    panel: css.getPropertyValue("--panel").trim(),
    line: css.getPropertyValue("--line").trim(),
    text: css.getPropertyValue("--text").trim(),
    muted: css.getPropertyValue("--muted").trim(),
    dim: css.getPropertyValue("--dim").trim(),
    accent: css.getPropertyValue("--accent").trim(),
  };
  const MODE_LABEL = {
    powered_descent: "POWERED DESCENT",
    terminal_descent: "TERMINAL DESCENT",
    landed: "LANDED",
    abort: "ABORT / SAFE MODE",
  };
  const $ = (id) => document.getElementById(id);
  const fmt = (x, d = 1) => (Number.isFinite(x) ? x.toFixed(d) : "–");
  const t0 = S.t[0];
  const tEnd = S.t[N - 1];

  // ---------- playback state ----------
  const state = { t: t0, playing: false, speed: 1, cam: "overview" };
  function indexAt(t) {
    let lo = 0, hi = N - 1;
    if (t <= S.t[0]) return 0;
    if (t >= S.t[hi]) return hi;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (S.t[mid] <= t) lo = mid; else hi = mid;
    }
    return lo;
  }

  // ---------- canvas helpers ----------
  function fit(canvas) {
    const r = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(1, Math.round(r.width * dpr));
    const h = Math.max(1, Math.round(r.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w: r.width, h: r.height };
  }

  // ---------- header, summary ----------
  $("source").textContent = DATA.source + (META.fault && META.fault !== "none" ? "  ·  injected: " + META.fault : "");
  (() => {
    const s = DATA.summary || {};
    const pills = [];
    if (s.type === "summary") {
      pills.push(`<span class="pill ${s.success ? "on" : ""}">${s.success ? "SOFT LANDING" : "LANDING FAILED"}</span>`);
      pills.push(`<span class="pill">miss ${fmt(s.radial_miss, 2)} m</span>`);
      pills.push(`<span class="pill">v<sub>z</sub> ${fmt(s.vertical_speed, 2)} m/s</span>`);
      pills.push(`<span class="pill">tilt ${fmt(s.tilt_deg, 2)}°</span>`);
    }
    $("outcome").innerHTML = pills.join("");
  })();

  (() => {
    const rows = [];
    const s = DATA.summary || {};
    const add = (k, v) => rows.push(`<span class="k">${k}</span><span class="v">${v}</span>`);
    if (s.type === "summary") {
      add("touchdown", `T+${fmt(s.touchdown_time, 2)} s`);
      add("radial miss", `${fmt(s.radial_miss, 3)} m`);
      add("vertical / horizontal", `${fmt(s.vertical_speed, 2)} / ${fmt(s.horizontal_speed, 2)} m/s`);
      add("tilt / rate", `${fmt(s.tilt_deg, 2)}° / ${fmt(s.rate_deg_s, 2)}°/s`);
      add("propellant left", `${fmt(s.prop_remaining, 1)} kg`);
      if (s.guidance) add("G-FOLD solves / cycles", `${s.guidance.solves} / ${s.guidance.cycles}`);
    }
    const d = DATA.dispersion;
    if (d) {
      const m = d.summary;
      rows.push('<span class="sep"></span>');
      add("Monte Carlo runs", `${d.runs}`);
      add("success rate", `${fmt(100 * m.success_rate, 1)} %`);
      add("CEP50 / CEP95", `${fmt(m.miss.cep50, 2)} / ${fmt(m.miss.cep95, 2)} m`);
      add("3σ radial (p99.73)", `${fmt(m.miss.radial_3sigma, 2)} m`);
      add("95% ellipse a × b", `${fmt(m.ellipse95.semi_major, 2)} × ${fmt(m.ellipse95.semi_minor, 2)} m`);
      add("touchdown v<sub>z</sub> p95", `${fmt(m.vertical_speed.p95, 2)} m/s`);
      add("propellant left p5", `${fmt(m.prop_remaining_kg.p5, 1)} kg`);
      if (m.by_fault) {
        for (const [k, v] of Object.entries(m.by_fault)) add("&nbsp;&nbsp;" + k.replace(/_/g, " "), `${fmt(100 * v.success_rate, 1)} % of ${v.runs}`);
      }
    }
    $("summary").innerHTML = rows.join("");
  })();

  // ---------- HUD and faults ----------
  const hud = $("hud");
  function hudCell(k, v, u, big) {
    return `<div class="${big ? "big" : ""}"><div><div class="k">${k}</div><div class="v">${v}<span class="u">${u || ""}</span></div></div>${big || ""}</div>`;
  }
  function renderHud(i) {
    const mode = DATA.modes[S.mode[i]];
    const modePill = `<span class="pill ${mode === "landed" ? "on" : mode === "abort" ? "on" : ""}">${MODE_LABEL[mode] || mode}</span>`;
    hud.innerHTML =
      hudCell("mission time", "T+" + fmt(S.t[i] - t0, 2), "s", modePill) +
      hudCell("altitude (gear)", fmt(Math.max(0, S.alt[i]), 1), "m") +
      hudCell("vertical speed", fmt(S.vz[i], 1), "m/s") +
      hudCell("horizontal speed", fmt(S.vh[i], 2), "m/s") +
      hudCell("throttle", fmt(100 * S.throttle[i], 0), "%") +
      hudCell("propellant", fmt(S.prop[i], 1), "kg") +
      hudCell("guidance t-go", S.mode[i] === 0 && S.t_go[i] > 0 ? fmt(S.t_go[i], 1) : "–", "s");
  }
  function renderFaults(i) {
    const bits = S.faults[i];
    $("faults").innerHTML = DATA.fault_names
      .map((n, k) => `<span class="pill ${bits & (1 << k) ? "on" : ""}">${n.replace(/_/g, " ")}</span>`)
      .join("");
  }

  // ---------- 3D scene ----------
  const scene = $("scene");
  let bbox = (() => {
    const b = { min: [Infinity, Infinity, 0], max: [-Infinity, -Infinity, -Infinity] };
    for (let i = 0; i < N; i++) {
      const p = [S.px[i], S.py[i], S.pz[i]];
      for (let k = 0; k < 3; k++) {
        b.min[k] = Math.min(b.min[k], p[k]);
        b.max[k] = Math.max(b.max[k], p[k]);
      }
    }
    for (let k = 0; k < 2; k++) {
      b.min[k] = Math.min(b.min[k], PAD[k] - 20);
      b.max[k] = Math.max(b.max[k], PAD[k] + 20);
    }
    return b;
  })();
  const center = [0, 1, 2].map((k) => 0.5 * (bbox.min[k] + bbox.max[k]));
  const extent = Math.max(bbox.max[0] - bbox.min[0], bbox.max[1] - bbox.min[1], bbox.max[2] - bbox.min[2]);
  const cam = { yaw: -2.2, pitch: 0.22, dist: extent * 2.0, target: center.slice(), followDist: 70 };

  function camBasis() {
    const cp = Math.cos(cam.pitch);
    const eye = [
      cam.target[0] + cam.dist * cp * Math.cos(cam.yaw),
      cam.target[1] + cam.dist * cp * Math.sin(cam.yaw),
      cam.target[2] + cam.dist * Math.sin(cam.pitch),
    ];
    const f = norm(sub(cam.target, eye));
    let r = cross(f, [0, 0, 1]);
    if (len(r) < 1e-6) r = [1, 0, 0];
    r = norm(r);
    const u = cross(r, f);
    return { eye, f, r, u };
  }
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const scl = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const len = (a) => Math.sqrt(dot(a, a));
  const norm = (a) => scl(a, 1 / (len(a) || 1));
  function rotate(q, v) {
    // q = [w, x, y, z], body -> world.
    const u = [q[1], q[2], q[3]];
    const t = scl(cross(u, v), 2);
    return add3(add3(v, scl(t, q[0])), cross(u, t));
  }

  function makeProjector(w, h) {
    const B = camBasis();
    const focal = 0.5 * h / Math.tan((40 * Math.PI) / 360);
    const near = Math.max(0.05, cam.dist * 1e-3);
    const toCam = (p) => {
      const d = sub(p, B.eye);
      return [dot(d, B.r), dot(d, B.u), dot(d, B.f)];
    };
    const toScreen = (c) => [w / 2 + (focal * c[0]) / c[2], h / 2 - (focal * c[1]) / c[2]];
    return {
      point(p) {
        const c = toCam(p);
        return c[2] > near ? toScreen(c) : null;
      },
      segment(a, b) {
        let ca = toCam(a), cb = toCam(b);
        if (ca[2] <= near && cb[2] <= near) return null;
        if (ca[2] <= near) ca = lerpNear(cb, ca, near);
        else if (cb[2] <= near) cb = lerpNear(ca, cb, near);
        return [toScreen(ca), toScreen(cb)];
      },
      pixelsPerMeter(p) {
        const c = toCam(p);
        return c[2] > near ? focal / c[2] : 0;
      },
    };
  }
  function lerpNear(inside, outside, near) {
    const f = (inside[2] - near) / (inside[2] - outside[2]);
    return [inside[0] + (outside[0] - inside[0]) * f, inside[1] + (outside[1] - inside[1]) * f, near];
  }

  function polyline(ctx, P, pts, color, width, dash) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    let pen = false;
    for (let k = 1; k < pts.length; k++) {
      const s = P.segment(pts[k - 1], pts[k]);
      if (!s) {
        pen = false;
        continue;
      }
      if (!pen) ctx.moveTo(s[0][0], s[0][1]);
      ctx.lineTo(s[1][0], s[1][1]);
      pen = true;
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  const truthPts = Array.from({ length: N }, (_, i) => [S.px[i], S.py[i], S.pz[i]]);
  const estPts = Array.from({ length: N }, (_, i) => [S.ex[i], S.ey[i], S.ez[i]]);

  function niceStep(span) {
    const raw = span / 8;
    const p = Math.pow(10, Math.floor(Math.log10(raw)));
    for (const m of [1, 2, 5, 10]) if (m * p >= raw) return m * p;
    return 10 * p;
  }

  function drawScene() {
    const { ctx, w, h } = fit(scene);
    ctx.fillStyle = C.panel;
    ctx.fillRect(0, 0, w, h);
    const i = indexAt(state.t);
    const pos = truthPts[i];
    if (state.cam === "follow") {
      cam.target = pos.slice();
      cam.dist = cam.followDist;
    }
    const P = makeProjector(w, h);

    // Ground grid.
    const span = Math.max(bbox.max[0] - bbox.min[0], bbox.max[1] - bbox.min[1]) * 1.6 + 60;
    const step = state.cam === "follow" ? niceStep(cam.dist * 2) : niceStep(span);
    const gx0 = Math.floor((center[0] - span) / step) * step;
    const gy0 = Math.floor((center[1] - span) / step) * step;
    const n = Math.min(120, Math.ceil((2 * span) / step));
    const gridC = state.cam === "follow" ? [pos[0], pos[1]] : [center[0], center[1]];
    const gxs = state.cam === "follow" ? Math.floor((gridC[0] - 10 * step) / step) * step : gx0;
    const gys = state.cam === "follow" ? Math.floor((gridC[1] - 10 * step) / step) * step : gy0;
    const gn = state.cam === "follow" ? 20 : n;
    for (let k = 0; k <= gn; k++) {
      const x = gxs + k * step, y = gys + k * step;
      polyline(ctx, P, [[x, gys, 0], [x, gys + gn * step, 0]], C.line, 1);
      polyline(ctx, P, [[gxs, y, 0], [gxs + gn * step, y, 0]], C.line, 1);
    }

    // Monte Carlo touchdown cloud on the ground.
    const disp = DATA.dispersion;
    if (disp) {
      for (const p of disp.points) {
        const s = P.point([p[0], p[1], 0]);
        if (!s) continue;
        ctx.fillStyle = p[2] ? C.muted : "transparent";
        ctx.strokeStyle = C.muted;
        ctx.beginPath();
        ctx.arc(s[0], s[1], 1.6, 0, 2 * Math.PI);
        if (p[2]) ctx.fill(); else ctx.stroke();
      }
    }

    // Pad, target ring and gate.
    const ring = (r, color, width) => {
      const pts = [];
      for (let k = 0; k <= 48; k++) {
        const a = (k / 48) * 2 * Math.PI;
        pts.push([PAD[0] + r * Math.cos(a), PAD[1] + r * Math.sin(a), PAD[2]]);
      }
      polyline(ctx, P, pts, color, width);
    };
    ring(META.pad_radius || 5, C.accent, 1.5);
    ring(1, C.text, 1);
    const ppm = P.pixelsPerMeter(PAD);
    if (ppm * (META.pad_radius || 5) < 6) {
      const s = P.point(PAD);
      if (s) {
        ctx.strokeStyle = C.accent;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(s[0] - 7, s[1]); ctx.lineTo(s[0] + 7, s[1]);
        ctx.moveTo(s[0], s[1] - 7); ctx.lineTo(s[0], s[1] + 7);
        ctx.stroke();
      }
    }
    const gate = [PAD[0], PAD[1], PAD[2] + V.gear_height + (META.gate_height || 15)];
    const gs = P.point(gate);
    if (gs) {
      ctx.strokeStyle = C.muted;
      ctx.lineWidth = 1;
      ctx.strokeRect(gs[0] - 3, gs[1] - 3, 6, 6);
    }

    // Trajectories: future (dim), flown (accent), estimate, active plan.
    polyline(ctx, P, truthPts.slice(i), C.dim, 1.2);
    polyline(ctx, P, truthPts.slice(0, i + 1), C.accent, 2);
    polyline(ctx, P, estPts.slice(0, i + 1), C.text, 1, [3, 3]);
    let plan = null;
    for (const p of DATA.plans) if (p.t <= state.t + 1e-9) plan = p; else break;
    if (plan && S.mode[i] === 0) polyline(ctx, P, plan.pos, C.muted, 1, [1, 3]);

    // Drop line to the ground under the vehicle.
    polyline(ctx, P, [pos, [pos[0], pos[1], 0]], C.line, 1, [2, 4]);

    // Vehicle, exaggerated in scale so it stays legible from far away.
    const q = [S.qw[i], S.qx[i], S.qy[i], S.qz[i]];
    const pxPerM = P.pixelsPerMeter(pos);
    const exaggeration = Math.max(1, 38 / Math.max(1e-6, pxPerM * V.body_length));
    $("scale-note").textContent = exaggeration > 1.05 ? `vehicle drawn ×${exaggeration.toFixed(0)}` : "";
    const k = exaggeration;
    const body = (x, y, z) => add3(pos, scl(rotate(q, [x, y, z]), k));
    const R = V.body_radius, base = -V.gear_height, top = V.body_length - V.gear_height;
    const ringPts = (z, r) => Array.from({ length: 17 }, (_, j) => {
      const a = (j / 16) * 2 * Math.PI;
      return body(r * Math.cos(a), r * Math.sin(a), z);
    });
    // Plume first so the body draws over it.
    if (S.throttle[i] > 0 && S.mode[i] !== 2) {
      const gxr = (S.gx[i] * Math.PI) / 180, gyr = (S.gy[i] * Math.PI) / 180;
      const d = [Math.sin(gxr) * Math.cos(gyr), Math.sin(gyr), Math.cos(gxr) * Math.cos(gyr)];
      const L = 2 + 9 * S.throttle[i];
      const nozzle = body(0, 0, base + 0.4);
      const tip = add3(nozzle, scl(rotate(q, d), -L * k));
      const a = P.point(nozzle), b = P.point(tip);
      if (a && b) {
        const grad = ctx.createLinearGradient(a[0], a[1], b[0], b[1]);
        grad.addColorStop(0, C.accent);
        grad.addColorStop(1, "rgba(123,131,255,0)");
        ctx.strokeStyle = grad;
        ctx.lineCap = "round";
        ctx.lineWidth = Math.max(2, R * k * pxPerM * 0.9);
        ctx.beginPath();
        ctx.moveTo(a[0], a[1]);
        ctx.lineTo(b[0], b[1]);
        ctx.stroke();
        ctx.lineCap = "butt";
      }
    }
    // Silhouette: fill the projected hull of the cylinder.
    const hull = ringPts(base + 0.6, R).concat(ringPts(top - 0.6, R)).map((p) => P.point(p)).filter(Boolean);
    if (hull.length > 3) {
      const hp = convexHull(hull);
      ctx.fillStyle = "#c9ccd2";
      ctx.beginPath();
      hp.forEach((p, j) => (j ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
      ctx.closePath();
      ctx.fill();
    }
    polyline(ctx, P, ringPts(top - 0.6, R), C.text, 1);
    polyline(ctx, P, [body(0, 0, top - 0.6), body(0, 0, top + 0.4)], C.text, 1.5);
    for (let j = 0; j < 4; j++) {
      const a = (j / 4) * 2 * Math.PI + Math.PI / 4;
      polyline(ctx, P, [body(R * Math.cos(a), R * Math.sin(a), base + 1.6), body(2.2 * R * Math.cos(a), 2.2 * R * Math.sin(a), base)], C.text, 1.2);
    }
  }

  function convexHull(points) {
    const p = points.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lower = [], upper = [];
    for (const q of p) {
      while (lower.length >= 2 && cr(lower[lower.length - 2], lower[lower.length - 1], q) <= 0) lower.pop();
      lower.push(q);
    }
    for (let i = p.length - 1; i >= 0; i--) {
      const q = p[i];
      while (upper.length >= 2 && cr(upper[upper.length - 2], upper[upper.length - 1], q) <= 0) upper.pop();
      upper.push(q);
    }
    return lower.slice(0, -1).concat(upper.slice(0, -1));
  }

  // Camera interaction.
  let drag = null;
  scene.addEventListener("pointerdown", (e) => {
    drag = { x: e.clientX, y: e.clientY, yaw: cam.yaw, pitch: cam.pitch };
    scene.setPointerCapture(e.pointerId);
  });
  scene.addEventListener("pointermove", (e) => {
    if (!drag) return;
    cam.yaw = drag.yaw - (e.clientX - drag.x) * 0.006;
    cam.pitch = Math.max(-0.05, Math.min(1.55, drag.pitch + (e.clientY - drag.y) * 0.006));
    if (state.cam === "top") setCam("overview", true);
    requestDraw();
  });
  scene.addEventListener("pointerup", () => (drag = null));
  scene.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      const f = Math.exp(e.deltaY * 0.001);
      if (state.cam === "follow") cam.followDist = Math.max(8, Math.min(2000, cam.followDist * f));
      else cam.dist = Math.max(10, Math.min(20000, cam.dist * f));
      requestDraw();
    },
    { passive: false }
  );
  function setCam(mode, keepAngles) {
    state.cam = mode;
    for (const b of document.querySelectorAll("[data-cam]")) b.classList.toggle("on", b.dataset.cam === mode);
    if (keepAngles) return;
    if (mode === "overview") {
      cam.target = center.slice();
      cam.dist = extent * 2.0;
      cam.pitch = 0.22;
    } else if (mode === "top") {
      cam.target = [center[0], center[1], 0];
      cam.dist = Math.max(bbox.max[0] - bbox.min[0], bbox.max[1] - bbox.min[1]) * 1.8 + 80;
      cam.pitch = 1.55;
    } else {
      cam.pitch = 0.2;
    }
    requestDraw();
  }
  for (const b of document.querySelectorAll("[data-cam]")) b.addEventListener("click", () => setCam(b.dataset.cam));

  // ---------- dispersion panel ----------
  const dispCanvas = $("dispersion");
  function drawDispersion() {
    const { ctx, w, h } = fit(dispCanvas);
    ctx.fillStyle = C.panel;
    ctx.fillRect(0, 0, w, h);
    const d = DATA.dispersion;
    const sum = DATA.summary || {};
    const mine = sum.touchdown_pos && Number.isFinite(sum.touchdown_pos[0]) ? sum.touchdown_pos : null;
    const padR = META.pad_radius || 5;
    let half = padR * 1.3;
    let e = null, cep50 = null, cep95 = null;
    if (d) {
      e = d.summary.ellipse95;
      cep50 = d.summary.miss.cep50;
      cep95 = d.summary.miss.cep95;
      half = Math.max(half, cep95 * 1.25, (Math.abs(e.center[0]) + e.semi_major) * 1.15, (Math.abs(e.center[1]) + e.semi_major) * 1.15);
    }
    if (mine) half = Math.max(half, Math.abs(mine[0] - PAD[0]) * 1.2, Math.abs(mine[1] - PAD[1]) * 1.2);
    const m = 26;
    const sc = (Math.min(w, h) - 2 * m) / (2 * half);
    const X = (x) => w / 2 + (x - PAD[0]) * sc;
    const Y = (y) => h / 2 - (y - PAD[1]) * sc;

    // Axes and ticks.
    ctx.strokeStyle = C.line;
    ctx.lineWidth = 1;
    const step = niceStep(2 * half);
    ctx.font = "10px " + css.getPropertyValue("--mono");
    ctx.fillStyle = C.dim;
    for (let v = -Math.floor(half / step) * step; v <= half; v += step) {
      ctx.beginPath(); ctx.moveTo(X(PAD[0] + v), m / 2); ctx.lineTo(X(PAD[0] + v), h - m / 2); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(m / 2, Y(PAD[1] + v)); ctx.lineTo(w - m / 2, Y(PAD[1] + v)); ctx.stroke();
      if (Math.abs(v) > 1e-9) ctx.fillText(`${+v.toFixed(2)}`, X(PAD[0] + v) + 2, h - 4);
    }
    ctx.fillText("E [m] →", w - 52, h / 2 - 4);
    ctx.fillText("N ↑", w / 2 + 4, 12);

    const circle = (r, color, dash, width) => {
      ctx.strokeStyle = color;
      ctx.setLineDash(dash || []);
      ctx.lineWidth = width || 1;
      ctx.beginPath();
      ctx.arc(X(PAD[0]), Y(PAD[1]), r * sc, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.setLineDash([]);
    };
    circle(padR, C.muted, [], 1);
    let off = 0;
    if (d) {
      if (cep50 > 0) circle(cep50, C.text, [2, 3]);
      if (cep95 > 0) circle(cep95, C.muted, [5, 4]);
      for (const p of d.points) {
        const x = X(p[0]), y = Y(p[1]);
        if (x < 0 || x > w || y < 0 || y > h) { off++; continue; }
        ctx.beginPath();
        ctx.arc(x, y, 2, 0, 2 * Math.PI);
        if (p[2]) { ctx.fillStyle = "rgba(230,232,235,0.55)"; ctx.fill(); }
        else { ctx.strokeStyle = C.text; ctx.lineWidth = 1; ctx.stroke(); }
      }
      // 95% ellipse.
      ctx.save();
      ctx.translate(X(e.center[0]), Y(e.center[1]));
      ctx.rotate(-e.angle);
      ctx.strokeStyle = C.accent;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.ellipse(0, 0, Math.max(0.5, e.semi_major * sc), Math.max(0.5, e.semi_minor * sc), 0, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.restore();
    }
    if (mine) {
      const x = X(mine[0]), y = Y(mine[1]);
      ctx.strokeStyle = C.accent;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x - 6, y - 6); ctx.lineTo(x + 6, y + 6);
      ctx.moveTo(x - 6, y + 6); ctx.lineTo(x + 6, y - 6);
      ctx.stroke();
    }
    const legend = [];
    if (d) {
      legend.push(`<span><b style="color:var(--accent)">—</b> 95% ellipse (successful)</span>`);
      legend.push(`<span>··· CEP50 ${fmt(cep50, 2)} m</span>`);
      legend.push(`<span>- - CEP95 ${fmt(cep95, 2)} m</span>`);
      legend.push(`<span>● success ○ failed${off ? ` (${off} off-plot)` : ""}</span>`);
    } else {
      legend.push("<span>no --dispersion report loaded</span>");
    }
    legend.push(`<span>pad r = ${padR} m</span>`);
    if (mine) legend.push(`<span><b style="color:var(--accent)">×</b> this flight</span>`);
    $("disp-legend").innerHTML = legend.join("");
  }

  // ---------- telemetry plots ----------
  const plotDefs = [
    { name: "Altitude", unit: "m", series: [{ y: S.alt, color: C.accent }], val: (i) => fmt(S.alt[i], 1) + " m" },
    {
      name: "Velocity  vertical · horizontal", unit: "m/s",
      series: [{ y: S.vz, color: C.accent }, { y: S.vh, color: C.muted }],
      val: (i) => `${fmt(S.vz[i], 1)} · ${fmt(S.vh[i], 2)}`,
    },
    {
      name: "Throttle · thrust efficiency", unit: "",
      series: [{ y: S.throttle, color: C.accent }, { y: S.eta, color: C.muted }], range: [0, 1.1],
      val: (i) => `${fmt(100 * S.throttle[i], 0)}% · η ${fmt(S.eta[i], 2)}`,
    },
    {
      name: "Gimbal  x · y (actual, dashed = cmd)", unit: "deg",
      series: [
        { y: S.gx_cmd, color: C.accent, dash: [2, 2], alpha: 0.5 },
        { y: S.gy_cmd, color: C.muted, dash: [2, 2], alpha: 0.5 },
        { y: S.gx, color: C.accent },
        { y: S.gy, color: C.muted },
      ],
      symmetric: true,
      val: (i) => `${fmt(S.gx[i], 2)}° · ${fmt(S.gy[i], 2)}°`,
    },
    { name: "Propellant", unit: "kg", series: [{ y: S.prop, color: C.accent }], val: (i) => fmt(S.prop[i], 1) + " kg" },
    { name: "Flight mode · faults", strip: true, val: (i) => (MODE_LABEL[DATA.modes[S.mode[i]]] || "").toLowerCase() },
  ];
  const plotsEl = $("plots");
  for (const p of plotDefs) {
    const div = document.createElement("div");
    div.className = "plot";
    div.innerHTML = `<div class="head"><span>${p.name}</span><span class="val"></span></div><canvas></canvas>`;
    plotsEl.appendChild(div);
    p.canvas = div.querySelector("canvas");
    p.valEl = div.querySelector(".val");
    p.cache = null;
  }
  function xOf(t, w) { return 34 + ((t - t0) / (tEnd - t0)) * (w - 40); }
  function renderPlotStatic(p) {
    const { w, h } = fit(p.canvas);
    const off = document.createElement("canvas");
    const dpr = window.devicePixelRatio || 1;
    off.width = Math.round(w * dpr);
    off.height = Math.round(h * dpr);
    const ctx = off.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.font = "10px " + css.getPropertyValue("--mono");
    if (p.strip) {
      const rows = 1 + DATA.fault_names.length;
      const rh = (h - 6) / rows;
      const shades = [C.dim, C.muted, C.text, C.accent];
      for (let i = 1; i < N; i++) {
        const x0 = xOf(S.t[i - 1], w), x1 = xOf(S.t[i], w) + 0.5;
        ctx.fillStyle = shades[S.mode[i]];
        ctx.fillRect(x0, 2, x1 - x0, rh - 2);
        for (let k = 0; k < DATA.fault_names.length; k++) {
          if (S.faults[i] & (1 << k)) {
            ctx.fillStyle = C.accent;
            ctx.fillRect(x0, 2 + (k + 1) * rh + rh * 0.25, x1 - x0, rh * 0.5);
          }
        }
      }
      ctx.fillStyle = C.dim;
      for (let k = 0; k < DATA.fault_names.length; k++) {
        ctx.fillRect(34, 2 + (k + 1) * rh + rh * 0.5, w - 40, 0.5);
      }
      ctx.fillText("mode", 0, 2 + rh * 0.8);
      ctx.fillText("flt", 0, 2 + rh * 2.6);
      return { canvas: off };
    }
    let lo = Infinity, hi = -Infinity;
    for (const s of p.series) for (const v of s.y) { if (v < lo) lo = v; if (v > hi) hi = v; }
    if (p.range) { lo = p.range[0]; hi = p.range[1]; }
    if (p.symmetric) { const a = Math.max(Math.abs(lo), Math.abs(hi), 0.5); lo = -a; hi = a; }
    if (hi - lo < 1e-9) { hi += 1; lo -= 1; }
    const pad = (hi - lo) * 0.08;
    lo -= pad; hi += pad;
    const Y = (v) => 4 + (1 - (v - lo) / (hi - lo)) * (h - 10);
    ctx.strokeStyle = C.line;
    ctx.lineWidth = 1;
    ctx.fillStyle = C.dim;
    const ticks = [lo + pad, (lo + hi) / 2, hi - pad];
    for (const v of ticks) {
      ctx.beginPath(); ctx.moveTo(34, Y(v)); ctx.lineTo(w - 6, Y(v)); ctx.stroke();
      ctx.fillText(Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(Math.abs(v) >= 10 ? 0 : 1), 0, Y(v) + 3);
    }
    if (lo < 0 && hi > 0) { ctx.strokeStyle = C.dim; ctx.beginPath(); ctx.moveTo(34, Y(0)); ctx.lineTo(w - 6, Y(0)); ctx.stroke(); }
    for (const s of p.series) {
      ctx.strokeStyle = s.color;
      ctx.globalAlpha = s.alpha || 1;
      ctx.setLineDash(s.dash || []);
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      const stride = Math.max(1, Math.floor(N / (w * 2)));
      for (let i = 0; i < N; i += stride) {
        const x = xOf(S.t[i], w), y = Y(s.y[i]);
        i ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1;
    }
    return { canvas: off };
  }
  function drawPlots(i) {
    for (const p of plotDefs) {
      const { ctx, w, h } = fit(p.canvas);
      if (!p.cache || p.cache.w !== w || p.cache.h !== h) {
        p.cache = renderPlotStatic(p);
        p.cache.w = w;
        p.cache.h = h;
      }
      ctx.clearRect(0, 0, w, h);
      ctx.drawImage(p.cache.canvas, 0, 0, w, h);
      const x = xOf(S.t[i], w);
      ctx.fillStyle = "rgba(10,11,13,0.45)";
      ctx.fillRect(x, 0, w - 6 - x, h);
      ctx.strokeStyle = C.text;
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
      p.valEl.textContent = p.val(i);
    }
  }

  // ---------- timeline ----------
  const scrub = $("scrub");
  const playBtn = $("play");
  function setPlaying(on) {
    state.playing = on;
    playBtn.innerHTML = on ? "&#10074;&#10074;" : "&#9654;";
    playBtn.setAttribute("aria-label", on ? "Pause" : "Play");
    if (on && state.t >= tEnd) state.t = t0;
    last = performance.now();
    requestDraw();
  }
  playBtn.addEventListener("click", () => setPlaying(!state.playing));
  scrub.addEventListener("input", () => {
    state.t = t0 + (scrub.value / 1000) * (tEnd - t0);
    requestDraw();
  });
  $("speed").addEventListener("change", (e) => (state.speed = parseFloat(e.target.value)));
  document.addEventListener("keydown", (e) => {
    if (e.target.tagName === "SELECT") return;
    if (e.code === "Space") { e.preventDefault(); setPlaying(!state.playing); }
    if (e.code === "ArrowRight") { state.t = Math.min(tEnd, state.t + 1); requestDraw(); }
    if (e.code === "ArrowLeft") { state.t = Math.max(t0, state.t - 1); requestDraw(); }
  });

  // ---------- frame loop ----------
  let last = performance.now();
  let pending = false;
  function requestDraw() {
    if (!pending) { pending = true; requestAnimationFrame(frame); }
  }
  function frame(now) {
    pending = false;
    if (state.playing) {
      state.t += ((now - last) / 1000) * state.speed;
      if (state.t >= tEnd) { state.t = tEnd; setPlaying(false); }
    }
    last = now;
    const i = indexAt(state.t);
    scrub.value = String(Math.round(((state.t - t0) / (tEnd - t0)) * 1000));
    $("clock").textContent = `T+${fmt(state.t - t0, 2)} / ${fmt(tEnd - t0, 2)} s`;
    renderHud(i);
    renderFaults(i);
    drawScene();
    drawPlots(i);
    if (state.playing) requestDraw();
  }
  window.addEventListener("resize", () => { drawDispersion(); requestDraw(); });

  // Initial state from the URL hash, e.g. #t=20&cam=follow&play
  const params = new URLSearchParams(location.hash.slice(1));
  if (params.has("t")) state.t = Math.max(t0, Math.min(tEnd, t0 + parseFloat(params.get("t")) || 0));
  if (params.has("speed")) state.speed = parseFloat(params.get("speed")) || 1;
  if (params.has("cam")) setCam(params.get("cam"));
  drawDispersion();
  requestDraw();
  if (params.has("play")) setPlaying(true);
  window.__viewerReady = true;
})();
