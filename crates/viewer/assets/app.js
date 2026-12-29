"use strict";
(() => {
  const S = DATA.series;
  const N = S.t.length;
  const META = DATA.meta;
  const V = META.vehicle;
  const PAD = META.pad;
  const $ = (id) => document.getElementById(id);
  const css = getComputedStyle(document.documentElement);
  const cssv = (k) => css.getPropertyValue(k).trim();
  const C = {
    bg: cssv("--bg"),
    panel: cssv("--panel"),
    line: cssv("--line"),
    text: cssv("--text"),
    muted: cssv("--muted"),
    dim: cssv("--dim"),
    accent: cssv("--accent"),
  };
  const rgb = (hex) => {
    const h = hex.replace("#", "");
    return [0, 2, 4].map((i) => parseInt(h.slice(i, i + 2), 16) / 255);
  };
  const RGB = { bg: rgb(C.bg), panel: rgb(C.panel), text: rgb(C.text), muted: rgb(C.muted), dim: rgb(C.dim), accent: rgb(C.accent) };
  const MODE_LABEL = {
    powered_descent: "POWERED DESCENT",
    terminal_descent: "TERMINAL DESCENT",
    landed: "LANDED",
    abort: "ABORT · SAFE MODE",
  };
  const fmt = (x, d = 1) => (Number.isFinite(x) ? x.toFixed(d) : "–");
  const t0 = S.t[0];
  const tEnd = S.t[N - 1];
  const RCS_MAX = V.rcs_max_torque || [1500, 1500, 300];
  const GIMBAL_MAX_DEG = ((V.gimbal_max || 0.14) * 180) / Math.PI;

  // ---------- small vector / matrix helpers (column-major 4x4) ----------
  const v3 = {
    add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
    sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
    scl: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
    dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
    cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
    len: (a) => Math.hypot(a[0], a[1], a[2]),
    norm: (a) => {
      const l = Math.hypot(a[0], a[1], a[2]) || 1;
      return [a[0] / l, a[1] / l, a[2] / l];
    },
    lerp: (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t],
  };
  const M = {
    ident: () => new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
    mul(a, b) {
      const o = new Float32Array(16);
      for (let c = 0; c < 4; c++)
        for (let r = 0; r < 4; r++) {
          let s = 0;
          for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
          o[c * 4 + r] = s;
        }
      return o;
    },
    persp(fovy, aspect, near, far) {
      const f = 1 / Math.tan(fovy / 2);
      const o = new Float32Array(16);
      o[0] = f / aspect;
      o[5] = f;
      o[10] = (far + near) / (near - far);
      o[11] = -1;
      o[14] = (2 * far * near) / (near - far);
      return o;
    },
    lookAt(eye, target, up) {
      const z = v3.norm(v3.sub(eye, target));
      let x = v3.cross(up, z);
      if (v3.len(x) < 1e-6) x = [1, 0, 0];
      x = v3.norm(x);
      const y = v3.cross(z, x);
      return new Float32Array([x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -v3.dot(x, eye), -v3.dot(y, eye), -v3.dot(z, eye), 1]);
    },
    translate: (t) => new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, t[0], t[1], t[2], 1]),
    scale: (s) => new Float32Array([s[0], 0, 0, 0, 0, s[1], 0, 0, 0, 0, s[2], 0, 0, 0, 0, 1]),
    // Rotation by angle about unit axis.
    rot(axis, a) {
      const [x, y, z] = v3.norm(axis);
      const c = Math.cos(a), s = Math.sin(a), t = 1 - c;
      return new Float32Array([t * x * x + c, t * x * y + s * z, t * x * z - s * y, 0, t * x * y - s * z, t * y * y + c, t * y * z + s * x, 0, t * x * z + s * y, t * y * z - s * x, t * z * z + c, 0, 0, 0, 0, 1]);
    },
    // Body-to-world rotation from a scalar-first quaternion.
    quat([w, x, y, z]) {
      return new Float32Array([
        1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y), 0,
        2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x), 0,
        2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y), 0,
        0, 0, 0, 1,
      ]);
    },
    apply(m, p) {
      return [m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12], m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13], m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]];
    },
  };
  const rotateQ = (q, v) => {
    const u = [q[1], q[2], q[3]];
    const t = v3.scl(v3.cross(u, v), 2);
    return v3.add(v3.add(v, v3.scl(t, q[0])), v3.cross(u, t));
  };

  // ---------- playback state ----------
  const state = { t: t0, playing: false, speed: 1 };
  function indexAt(t) {
    if (t <= S.t[0]) return 0;
    let lo = 0, hi = N - 1;
    if (t >= S.t[hi]) return hi;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (S.t[mid] <= t) lo = mid; else hi = mid;
    }
    return lo;
  }
  // Interpolated sample between ticks for smooth slow-motion playback.
  function sampleAt(t) {
    const i = indexAt(t);
    const j = Math.min(N - 1, i + 1);
    const f = j > i ? Math.max(0, Math.min(1, (t - S.t[i]) / (S.t[j] - S.t[i]))) : 0;
    const L = (a) => a[i] + (a[j] - a[i]) * f;
    let q = [S.qw[i], S.qx[i], S.qy[i], S.qz[i]];
    const q2 = [S.qw[j], S.qx[j], S.qy[j], S.qz[j]];
    const sgn = q[0] * q2[0] + q[1] * q2[1] + q[2] * q2[2] + q[3] * q2[3] < 0 ? -1 : 1;
    q = q.map((x, k) => x + (sgn * q2[k] - x) * f);
    const qn = Math.hypot(...q);
    return {
      i,
      pos: [L(S.px), L(S.py), L(S.pz)],
      q: q.map((x) => x / qn),
      com: L(S.com),
      throttle: L(S.throttle),
      gx: L(S.gx),
      gy: L(S.gy),
      alt: L(S.alt),
      rcs: [L(S.rcs_x), L(S.rcs_y), L(S.rcs_z)],
    };
  }

  // ---------- header and summary ----------
  $("source").textContent = DATA.source + (META.fault && META.fault !== "none" ? "  ·  injected: " + META.fault.replace(/_/g, " ") : "");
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
      add("95% ellipse a × b", `${fmt(m.ellipse95.semi_major, 2)} × ${fmt(m.ellipse95.semi_minor, 2)} m`);
      add("touchdown v<sub>z</sub> p95", `${fmt(m.vertical_speed.p95, 2)} m/s`);
      add("propellant left p5", `${fmt(m.prop_remaining_kg.p5, 1)} kg`);
      if (m.by_fault) {
        for (const [k, v] of Object.entries(m.by_fault)) add("&nbsp;&nbsp;" + k.replace(/_/g, " "), `${fmt(100 * v.success_rate, 1)} % of ${v.runs}`);
      }
    }
    $("summary").innerHTML = rows.join("");
  })();

  // ---------- HUD ----------
  const hud = {
    t: $("hud-t"), mode: $("hud-mode"), alt: $("hud-alt"), vz: $("hud-vz"), vh: $("hud-vh"),
    prop: $("hud-prop"), propBar: $("hud-prop-bar"), badges: $("badges"), faults: $("faults"),
    thr: $("hud-throttle"), gim: $("hud-gimbal"),
  };
  const arcPath = (cx, cy, r, a0, a1) => {
    const p = (a) => [cx + r * Math.cos(a), cy + r * Math.sin(a)];
    const [x0, y0] = p(a0), [x1, y1] = p(a1);
    const large = a1 - a0 > Math.PI ? 1 : 0;
    return `M ${x0.toFixed(2)} ${y0.toFixed(2)} A ${r} ${r} 0 ${large} 1 ${x1.toFixed(2)} ${y1.toFixed(2)}`;
  };
  const A0 = (135 * Math.PI) / 180, SWEEP = (270 * Math.PI) / 180;
  hud.thr.querySelector(".track").setAttribute("d", arcPath(32, 32, 24, A0, A0 + SWEEP));
  const propFull = S.prop[0];
  let lastFaults = -1, lastBadge = "";
  function renderHud(smp) {
    const i = smp.i;
    const unit = (v, u) => `${v}<span class="u">${u}</span>`;
    hud.t.textContent = "T+" + fmt(state.t - t0, 2);
    hud.mode.textContent = MODE_LABEL[DATA.modes[S.mode[i]]] || "";
    hud.alt.innerHTML = unit(fmt(Math.max(0, smp.alt), 1), "m");
    hud.vz.innerHTML = unit(fmt(S.vz[i], 1), "m/s");
    hud.vh.innerHTML = unit(fmt(S.vh[i], 2), "m/s");
    const th = Math.max(0, Math.min(1, smp.throttle));
    hud.thr.querySelector(".fill").setAttribute("d", th > 0.002 ? arcPath(32, 32, 24, A0, A0 + SWEEP * th) : "");
    hud.thr.querySelector(".gv").textContent = `${Math.round(100 * th)}%`;
    const gm = (g) => Math.max(-1, Math.min(1, g / GIMBAL_MAX_DEG));
    const cmd = hud.gim.querySelector(".cmd"), act = hud.gim.querySelector(".act");
    cmd.setAttribute("cx", (32 + 24 * gm(S.gx_cmd[i])).toFixed(2));
    cmd.setAttribute("cy", (30 - 24 * gm(S.gy_cmd[i])).toFixed(2));
    act.setAttribute("cx", (32 + 24 * gm(smp.gx)).toFixed(2));
    act.setAttribute("cy", (30 - 24 * gm(smp.gy)).toFixed(2));
    hud.propBar.style.width = `${Math.max(0, Math.min(100, (100 * S.prop[i]) / propFull)).toFixed(1)}%`;
    hud.prop.textContent = `${fmt(S.prop[i], 1)} kg`;
    // Badges: slosh amplitude and active faults only.
    const slosh = Math.hypot(S.slosh_x[i], S.slosh_y[i]);
    const bits = S.faults[i];
    const active = DATA.fault_names.filter((_, k) => bits & (1 << k));
    const badge =
      `<span class="pill ${slosh > 5 ? "on" : ""}">SLOSH ${fmt(slosh, 1)} cm</span>` +
      (active.length ? active.map((n) => `<span class="pill on">${n.replace(/_/g, " ").toUpperCase()}</span>`).join("") : `<span class="pill">NO FAULTS</span>`);
    if (badge !== lastBadge) {
      hud.badges.innerHTML = badge;
      lastBadge = badge;
    }
    if (bits !== lastFaults) {
      hud.faults.innerHTML = DATA.fault_names.map((n, k) => `<span class="pill ${bits & (1 << k) ? "on" : ""}">${n.replace(/_/g, " ")}</span>`).join("");
      lastFaults = bits;
    }
  }

  // ---------- WebGL ----------
  const glCanvas = $("gl");
  const overlay = $("overlay");
  const gl = glCanvas.getContext("webgl2", { antialias: true, alpha: false });
  if (!gl) {
    const msg = document.createElement("div");
    msg.className = "nogl";
    msg.textContent = "WebGL2 is not available in this browser; telemetry panels still work.";
    glCanvas.parentElement.appendChild(msg);
  }

  function program(vs, fs) {
    const mk = (type, src) => {
      const sh = gl.createShader(type);
      gl.shaderSource(sh, src);
      gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(sh));
      return sh;
    };
    const p = gl.createProgram();
    gl.attachShader(p, mk(gl.VERTEX_SHADER, vs));
    gl.attachShader(p, mk(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    const u = {};
    const n = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS);
    for (let k = 0; k < n; k++) {
      const info = gl.getActiveUniform(p, k);
      u[info.name] = gl.getUniformLocation(p, info.name);
    }
    return { p, u };
  }
  const H = "#version 300 es\nprecision highp float;\n";
  const SRC = {
    meshVS: H + `in vec3 a_pos; in vec3 a_nrm;
      uniform mat4 u_vp, u_model;
      out vec3 v_nrm; out vec3 v_world;
      void main() { vec4 w = u_model * vec4(a_pos, 1.0); v_world = w.xyz; v_nrm = mat3(u_model) * a_nrm; gl_Position = u_vp * w; }`,
    meshFS: H + `in vec3 v_nrm; in vec3 v_world; out vec4 o;
      uniform vec3 u_color, u_sun, u_eye, u_bg, u_rim; uniform float u_fog, u_gloss;
      void main() {
        vec3 n = normalize(v_nrm); vec3 v = normalize(u_eye - v_world);
        if (dot(n, v) < 0.0) n = -n;
        float diff = max(dot(n, u_sun), 0.0);
        float fill = max(dot(n, v), 0.0) * 0.32;
        vec3 amb = mix(vec3(0.06, 0.065, 0.075), vec3(0.22, 0.24, 0.29), 0.5 + 0.5 * n.z) + fill;
        vec3 h = normalize(u_sun + v);
        float spec = pow(max(dot(n, h), 0.0), 60.0) * u_gloss;
        float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.35;
        vec3 c = u_color * (amb + diff * vec3(1.0, 0.97, 0.92)) + spec + rim * u_rim;
        float f = 1.0 - exp(-length(u_eye - v_world) / u_fog);
        o = vec4(mix(c, u_bg, f * 0.9), 1.0);
      }`,
    groundVS: H + `in vec2 a_pos; uniform mat4 u_vp; out vec3 v_world;
      void main() { v_world = vec3(a_pos, 0.0); gl_Position = u_vp * vec4(v_world, 1.0); }`,
    groundFS: H + `in vec3 v_world; out vec4 o;
      uniform vec3 u_eye, u_bg, u_accent, u_grid, u_ring;
      uniform vec2 u_pad; uniform float u_padR, u_scale, u_fog;
      uniform vec4 u_ell; uniform float u_ellAng, u_hasEll, u_cep95;
      uniform vec3 u_shadow;
      float grid(vec2 p, float s) {
        vec2 g = p / s; vec2 fw = fwidth(g);
        vec2 d = abs(fract(g - 0.5) - 0.5) / max(fw, vec2(1e-6));
        float a = 1.0 - min(min(d.x, d.y), 1.0);
        return a * (1.0 - smoothstep(0.06, 0.3, max(fw.x, fw.y)));
      }
      float ring(float r, float R, float w) { return 1.0 - clamp(abs(r - R) / max(fwidth(r), 1e-6) - 0.5 * w + 0.5, 0.0, 1.0); }
      void main() {
        vec2 p = v_world.xy;
        float dist = length(u_eye - v_world);
        vec3 col = mix(u_bg, vec3(0.06, 0.068, 0.08), 0.85);
        col = mix(col, u_grid, max(grid(p, u_scale) * 0.45, grid(p, u_scale * 5.0) * 0.8));
        // Soft contact shadow under the vehicle.
        float sr = length(p - u_shadow.xy);
        col *= 1.0 - u_shadow.z * exp(-sr * sr / 9.0);
        // Pad disk, range rings and centre mark.
        float r = length(p - u_pad);
        float fwr = max(fwidth(r), 1e-6);
        col = mix(col, vec3(0.11, 0.12, 0.14), 1.0 - smoothstep(u_padR - fwr, u_padR + fwr, r));
        float rings = max(max(ring(r, 10.0, 1.0), ring(r, 25.0, 1.0)), max(ring(r, 50.0, 1.0), max(ring(r, 100.0, 1.0), ring(r, 250.0, 1.0))));
        col = mix(col, u_ring, rings * 0.55);
        col = mix(col, u_accent, ring(r, u_padR, 2.0));
        vec2 q = p - u_pad; vec2 fq = max(fwidth(q), vec2(1e-6));
        float cross = (1.0 - clamp(abs(q.x) / fq.x - 0.5, 0.0, 1.0)) + (1.0 - clamp(abs(q.y) / fq.y - 0.5, 0.0, 1.0));
        col = mix(col, u_ring, clamp(cross, 0.0, 1.0) * step(r, u_padR * 0.55) * 0.8);
        if (u_hasEll > 0.5) {
          vec2 d = p - u_ell.xy; float c = cos(u_ellAng), s = sin(u_ellAng);
          vec2 e = vec2(c * d.x + s * d.y, -s * d.x + c * d.y) / u_ell.zw;
          float er = length(e);
          col = mix(col, u_accent, (1.0 - smoothstep(0.0, 1.0, er)) * 0.07 + ring(er, 1.0, 2.0) * 0.95);
          float dash = step(0.5, fract(atan(q.y, q.x) * 18.0 / 6.2831853));
          col = mix(col, u_ring, ring(r, u_cep95, 1.0) * dash * 0.8);
        }
        float haze = exp(-dist / u_fog);
        o = vec4(mix(u_bg, col, haze), 1.0);
      }`,
    ribbonVS: H + `in vec3 a_pos; in vec3 a_prev; in vec3 a_next; in float a_side; in float a_dist;
      uniform mat4 u_vp; uniform vec2 u_res; uniform float u_width;
      out float v_dist;
      void main() {
        vec4 c = u_vp * vec4(a_pos, 1.0); vec4 p = u_vp * vec4(a_prev, 1.0); vec4 n = u_vp * vec4(a_next, 1.0);
        v_dist = a_dist;
        if (c.w <= 1e-4) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); return; }
        vec2 sc = c.xy / c.w * u_res * 0.5;
        vec2 sp = p.w > 1e-4 ? p.xy / p.w * u_res * 0.5 : sc;
        vec2 sn = n.w > 1e-4 ? n.xy / n.w * u_res * 0.5 : sc;
        vec2 d1 = sc - sp, d2 = sn - sc;
        vec2 dir = vec2(0.0);
        if (dot(d1, d1) > 1e-8) dir += normalize(d1);
        if (dot(d2, d2) > 1e-8) dir += normalize(d2);
        dir = dot(dir, dir) > 1e-8 ? normalize(dir) : vec2(1.0, 0.0);
        vec2 off = vec2(-dir.y, dir.x) * u_width * 0.5 * a_side;
        gl_Position = vec4(c.xy + off / (u_res * 0.5) * c.w, c.z, c.w);
      }`,
    ribbonFS: H + `in float v_dist; out vec4 o; uniform vec4 u_color; uniform float u_dash;
      void main() { if (u_dash > 0.0 && mod(v_dist, 2.0 * u_dash) > u_dash) discard; o = u_color; }`,
    pointVS: H + `in vec3 a_pos; in float a_ok; uniform mat4 u_vp; uniform float u_size; out float v_ok;
      void main() { v_ok = a_ok; gl_Position = u_vp * vec4(a_pos, 1.0); gl_PointSize = u_size; }`,
    pointFS: H + `in float v_ok; out vec4 o; uniform vec3 u_color; uniform float u_size;
      void main() {
        float r = length(gl_PointCoord * 2.0 - 1.0) * u_size * 0.5; float R = u_size * 0.5 - 0.5;
        float a = v_ok > 0.5 ? 1.0 - smoothstep(R - 1.0, R, r) : (1.0 - smoothstep(0.6, 1.2, abs(r - (R - 1.0))));
        if (a <= 0.01) discard;
        o = vec4(u_color, a * 0.75);
      }`,
    plumeVS: H + `in vec3 a_pos; in vec3 a_nrm; uniform mat4 u_vp, u_model; out float v_t; out float v_r;
      void main() { v_t = a_nrm.x; v_r = a_nrm.y; gl_Position = u_vp * u_model * vec4(a_pos, 1.0); }`,
    plumeFS: H + `in float v_t; in float v_r; out vec4 o; uniform vec3 u_accent; uniform float u_int, u_time;
      void main() {
        float flick = 0.9 + 0.1 * sin(u_time * 47.0 + v_t * 13.0);
        vec3 hot = mix(vec3(1.0, 0.97, 0.92), u_accent, smoothstep(0.0, 0.55, v_t));
        float a = pow(1.0 - v_t, 1.6) * u_int * flick;
        o = vec4(hot * a, a);
      }`,
    spriteVS: H + `in vec2 a_corner; uniform mat4 u_vp; uniform vec3 u_center, u_right, u_up; uniform float u_size;
      out vec2 v_uv;
      void main() { v_uv = a_corner; vec3 w = u_center + (u_right * a_corner.x + u_up * a_corner.y) * u_size; gl_Position = u_vp * vec4(w, 1.0); }`,
    spriteFS: H + `in vec2 v_uv; out vec4 o; uniform vec3 u_color; uniform float u_int;
      void main() { float r2 = dot(v_uv, v_uv); float a = exp(-r2 * 3.5) * u_int * (1.0 - smoothstep(0.8, 1.0, r2)); o = vec4(u_color * a, a); }`,
  };

  let P = null;
  const buffers = {};
  function makeVAO(prog, attribs, data, stride) {
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const buf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    let off = 0;
    for (const [name, size] of attribs) {
      const loc = gl.getAttribLocation(prog.p, name);
      if (loc >= 0) {
        gl.enableVertexAttribArray(loc);
        gl.vertexAttribPointer(loc, size, gl.FLOAT, false, stride * 4, off * 4);
      }
      off += size;
    }
    gl.bindVertexArray(null);
    return { vao, count: data.length / stride };
  }

  // ---------- procedural geometry (body stations, metres) ----------
  function pushTri(out, a, b, c, n) {
    for (const p of [a, b, c]) out.push(p[0], p[1], p[2], n[0], n[1], n[2]);
  }
  function lathe(out, profile, seg, xf) {
    // profile: [[radius, z], ...] revolved about z; smooth normals.
    for (let k = 0; k + 1 < profile.length; k++) {
      const [r0, z0] = profile[k], [r1, z1] = profile[k + 1];
      const dz = z1 - z0, dr = r1 - r0;
      const nl = Math.hypot(dz, dr) || 1;
      for (let s = 0; s < seg; s++) {
        const a0 = (s / seg) * 2 * Math.PI, a1 = ((s + 1) / seg) * 2 * Math.PI;
        const P0 = [r0 * Math.cos(a0), r0 * Math.sin(a0), z0], P1 = [r0 * Math.cos(a1), r0 * Math.sin(a1), z0];
        const Q0 = [r1 * Math.cos(a0), r1 * Math.sin(a0), z1], Q1 = [r1 * Math.cos(a1), r1 * Math.sin(a1), z1];
        const n0 = [(dz / nl) * Math.cos(a0), (dz / nl) * Math.sin(a0), -dr / nl];
        const n1 = [(dz / nl) * Math.cos(a1), (dz / nl) * Math.sin(a1), -dr / nl];
        const tf = (p) => (xf ? M.apply(xf, p) : p);
        const tn = (n) => (xf ? v3.norm(v3.sub(M.apply(xf, n), M.apply(xf, [0, 0, 0]))) : n);
        for (const [p, n] of [[P0, n0], [Q0, n0], [Q1, n1], [P0, n0], [Q1, n1], [P1, n1]]) {
          const tp = tf(p), tn2 = tn(n);
          out.push(tp[0], tp[1], tp[2], tn2[0], tn2[1], tn2[2]);
        }
      }
    }
  }
  function box(out, xf, sx, sy, sz) {
    const h = [sx / 2, sy / 2, sz / 2];
    const faces = [
      [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [[-1, 0, 0], [0, -1, 0], [0, 0, 1]],
      [[0, 1, 0], [-1, 0, 0], [0, 0, 1]], [[0, -1, 0], [1, 0, 0], [0, 0, 1]],
      [[0, 0, 1], [1, 0, 0], [0, 1, 0]], [[0, 0, -1], [-1, 0, 0], [0, 1, 0]],
    ];
    const o = M.apply(xf, [0, 0, 0]);
    for (const [n, u, w] of faces) {
      const c = [n[0] * h[0], n[1] * h[1], n[2] * h[2]];
      const hu = [u[0] * h[0], u[1] * h[1], u[2] * h[2]], hw = [w[0] * h[0], w[1] * h[1], w[2] * h[2]];
      const corner = (a, b) => M.apply(xf, v3.add(v3.add(c, v3.scl(hu, a)), v3.scl(hw, b)));
      const nn = v3.norm(v3.sub(M.apply(xf, n), o));
      const A = corner(-1, -1), B = corner(1, -1), Cc = corner(1, 1), D = corner(-1, 1);
      pushTri(out, A, B, Cc, nn);
      pushTri(out, A, Cc, D, nn);
    }
  }
  const R_BODY = V.body_radius || 0.9;
  const L_BODY = V.body_length || 8.0;
  const G_ST = V.gimbal_station ?? 0.5;
  const TUBE0 = 1.0;
  function buildVehicleMeshes(prog) {
    const body = [], dark = [], bell = [], leg = [], plume = [];
    // Body tube and nose cap (white).
    lathe(body, [[R_BODY * 0.92, TUBE0], [R_BODY, TUBE0 + 0.08], [R_BODY, L_BODY - 0.9]], 48);
    // Interstage band and top (dark).
    lathe(dark, [[R_BODY, L_BODY - 0.9], [R_BODY, L_BODY - 0.05], [R_BODY * 0.96, L_BODY], [0.0, L_BODY]], 48);
    // Engine section / octaweb skirt.
    lathe(dark, [[0.0, TUBE0 - 0.02], [R_BODY * 0.92, TUBE0 - 0.02], [R_BODY * 0.92, TUBE0]], 48);
    // Grid fins: four lattice panels on stubs.
    for (let k = 0; k < 4; k++) {
      const a = (k * Math.PI) / 2;
      const base = M.mul(M.rot([0, 0, 1], a), M.translate([R_BODY + 0.34, 0, L_BODY - 0.55]));
      box(dark, base, 0.62, 0.05, 0.62);
      for (let s = -1; s <= 1; s++) {
        box(dark, M.mul(base, M.translate([s * 0.2, 0, 0])), 0.025, 0.09, 0.6);
        box(dark, M.mul(base, M.translate([0, 0, s * 0.2])), 0.6, 0.09, 0.025);
      }
      box(dark, M.mul(M.rot([0, 0, 1], a), M.translate([R_BODY + 0.02, 0, L_BODY - 0.55])), 0.08, 0.12, 0.25);
    }
    // Engine bell, pivot at the origin, extending to -(G_ST) along -z.
    lathe(bell, [[0.16, 0.0], [0.2, -0.12], [0.3, -0.3], [0.42, -G_ST + 0.02], [0.45, -G_ST]], 32);
    // Landing leg along +z from its hinge, with a foot pad.
    box(leg, M.translate([0, 0, 1.0]), 0.12, 0.2, 2.0);
    box(leg, M.translate([0, 0, 2.02]), 0.42, 0.42, 0.06);
    // Plume cone along -z from the nozzle exit; a_nrm.x = axial fraction, a_nrm.y = radial.
    const segs = 32, rings = 12;
    for (let r = 0; r < rings; r++) {
      const t0 = r / rings, t1 = (r + 1) / rings;
      const rad = (t) => 0.42 + 0.9 * t;
      for (let s = 0; s < segs; s++) {
        const a0 = (s / segs) * 2 * Math.PI, a1 = ((s + 1) / segs) * 2 * Math.PI;
        const P = (t, a) => [rad(t) * Math.cos(a), rad(t) * Math.sin(a), -t];
        for (const [t, a] of [[t0, a0], [t1, a0], [t1, a1], [t0, a0], [t1, a1], [t0, a1]]) {
          const p = P(t, a);
          plume.push(p[0], p[1], p[2], t, 1, 0);
        }
      }
    }
    const attrs = [["a_pos", 3], ["a_nrm", 3]];
    return {
      body: makeVAO(prog.mesh, attrs, new Float32Array(body), 6),
      dark: makeVAO(prog.mesh, attrs, new Float32Array(dark), 6),
      bell: makeVAO(prog.mesh, attrs, new Float32Array(bell), 6),
      leg: makeVAO(prog.mesh, attrs, new Float32Array(leg), 6),
      plume: makeVAO(prog.plume, attrs, new Float32Array(plume), 6),
    };
  }

  // ---------- ribbons ----------
  function ribbonData(pts) {
    // Two vertices per point: pos(3) prev(3) next(3) side(1) dist(1).
    const n = pts.length;
    const out = new Float32Array(n * 2 * 11);
    let dist = 0;
    for (let k = 0; k < n; k++) {
      if (k > 0) dist += v3.len(v3.sub(pts[k], pts[k - 1]));
      const prev = pts[Math.max(0, k - 1)], next = pts[Math.min(n - 1, k + 1)];
      for (let s = 0; s < 2; s++) {
        const o = (k * 2 + s) * 11;
        out.set(pts[k], o);
        out.set(prev, o + 3);
        out.set(next, o + 6);
        out[o + 9] = s ? 1 : -1;
        out[o + 10] = dist;
      }
    }
    return out;
  }
  const RIB_ATTRS = [["a_pos", 3], ["a_prev", 3], ["a_next", 3], ["a_side", 1], ["a_dist", 1]];
  const truthPts = Array.from({ length: N }, (_, i) => [S.px[i], S.py[i], S.pz[i]]);
  const estPts = Array.from({ length: N }, (_, i) => [S.ex[i], S.ey[i], S.ez[i]]);
  const planCache = new Map();

  // ---------- scene extents ----------
  const bbox = (() => {
    const b = { min: [Infinity, Infinity, 0], max: [-Infinity, -Infinity, -Infinity] };
    for (const p of truthPts) for (let k = 0; k < 3; k++) { b.min[k] = Math.min(b.min[k], p[k]); b.max[k] = Math.max(b.max[k], p[k]); }
    for (let k = 0; k < 2; k++) { b.min[k] = Math.min(b.min[k], PAD[k] - 20); b.max[k] = Math.max(b.max[k], PAD[k] + 20); }
    return b;
  })();
  const center = [0, 1, 2].map((k) => 0.5 * (bbox.min[k] + bbox.max[k]));
  const extent = Math.max(bbox.max[0] - bbox.min[0], bbox.max[1] - bbox.min[1], bbox.max[2] - bbox.min[2]);
  // Side-on view relative to the horizontal approach direction.
  const approach = Math.atan2(truthPts[0][1] - PAD[1], truthPts[0][0] - PAD[0]);
  const baseYaw = approach - Math.PI / 2;

  if (gl) {
    P = {
      mesh: program(SRC.meshVS, SRC.meshFS),
      ground: program(SRC.groundVS, SRC.groundFS),
      ribbon: program(SRC.ribbonVS, SRC.ribbonFS),
      point: program(SRC.pointVS, SRC.pointFS),
      plume: program(SRC.plumeVS, SRC.plumeFS),
      sprite: program(SRC.spriteVS, SRC.spriteFS),
    };
    buffers.veh = buildVehicleMeshes(P);
    const G = 8000;
    buffers.ground = makeVAO(P.ground, [["a_pos", 2]], new Float32Array([PAD[0] - G, PAD[1] - G, PAD[0] + G, PAD[1] - G, PAD[0] + G, PAD[1] + G, PAD[0] - G, PAD[1] - G, PAD[0] + G, PAD[1] + G, PAD[0] - G, PAD[1] + G]), 2);
    buffers.truth = makeVAO(P.ribbon, RIB_ATTRS, ribbonData(truthPts), 11);
    buffers.est = makeVAO(P.ribbon, RIB_ATTRS, ribbonData(estPts), 11);
    buffers.sprite = makeVAO(P.sprite, [["a_corner", 2]], new Float32Array([-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1]), 2);
    if (DATA.dispersion) {
      const pts = [];
      // Touchdowns near the pad only; distant crash sites are listed in the
      // dispersion panel instead of cluttering the ground.
      for (const p of DATA.dispersion.points) {
        if (Math.hypot(p[0] - PAD[0], p[1] - PAD[1]) <= 25) pts.push(p[0], p[1], 0.05, p[2]);
      }
      buffers.points = makeVAO(P.point, [["a_pos", 3], ["a_ok", 1]], new Float32Array(pts), 4);
    }
  }
  function planVAO(plan) {
    if (!planCache.has(plan)) planCache.set(plan, makeVAO(P.ribbon, RIB_ATTRS, ribbonData(plan.pos), 11));
    return planCache.get(plan);
  }

  // ---------- camera presets ----------
  const cam = { preset: "follow", yawOff: 0, pitchOff: 0, zoom: 1, trans: null, last: null, wall0: performance.now() };
  function presetView(preset, smp) {
    const target = v3.add(smp.pos, [0, 0, -4.5 * cam.zoom]);
    const orbitAt = (yaw, pitch, dist) => {
      const cp = Math.cos(pitch);
      return v3.add(target, [dist * cp * Math.cos(yaw), dist * cp * Math.sin(yaw), dist * Math.sin(pitch)]);
    };
    const clampP = (p) => Math.max(-0.05, Math.min(1.5, p));
    switch (preset) {
      case "orbit": {
        const yaw = baseYaw + ((performance.now() - cam.wall0) / 1000) * 0.18 + cam.yawOff;
        return { eye: orbitAt(yaw, clampP(0.3 + cam.pitchOff), 70 * cam.zoom), target, fov: 42 };
      }
      case "pad": {
        const eye = v3.add(PAD, [62 * Math.cos(baseYaw - 0.5 + cam.yawOff), 62 * Math.sin(baseYaw - 0.5 + cam.yawOff), 2.2]);
        const d = v3.len(v3.sub(target, eye));
        const fov = Math.max(3, Math.min(55, ((2 * Math.atan((16 * cam.zoom) / d)) * 180) / Math.PI));
        return { eye, target, fov };
      }
      case "overview": {
        const dist = extent * 2.05 * cam.zoom;
        const tgt = [center[0], center[1], center[2] - 0.22 * extent];
        const pitch = clampP(0.3 + cam.pitchOff), cp = Math.cos(pitch), yaw = baseYaw + cam.yawOff;
        return { eye: v3.add(tgt, [dist * cp * Math.cos(yaw), dist * cp * Math.sin(yaw), dist * Math.sin(pitch)]), target: tgt, fov: 40 };
      }
      default:
        return { eye: orbitAt(baseYaw + cam.yawOff, clampP(0.16 + cam.pitchOff), 38 * cam.zoom), target, fov: 45 };
    }
  }
  function currentView(smp) {
    const want = presetView(cam.preset, smp);
    if (cam.trans) {
      const x = Math.min(1, (performance.now() - cam.trans.start) / 900);
      const e = x * x * (3 - 2 * x);
      const f = cam.trans.from;
      if (x >= 1) cam.trans = null;
      else return { eye: v3.lerp(f.eye, want.eye, e), target: v3.lerp(f.target, want.target, e), fov: f.fov + (want.fov - f.fov) * e };
    }
    return want;
  }
  function setCam(preset) {
    if (cam.last) cam.trans = { from: cam.last, start: performance.now() };
    cam.preset = preset;
    cam.yawOff = 0;
    cam.pitchOff = 0;
    cam.zoom = 1;
    for (const b of document.querySelectorAll("[data-cam]")) b.classList.toggle("on", b.dataset.cam === preset);
    requestDraw();
  }
  for (const b of document.querySelectorAll("[data-cam]")) b.addEventListener("click", () => setCam(b.dataset.cam));
  let drag = null;
  glCanvas.addEventListener("pointerdown", (e) => {
    drag = { x: e.clientX, y: e.clientY, yaw: cam.yawOff, pitch: cam.pitchOff };
    glCanvas.setPointerCapture(e.pointerId);
  });
  glCanvas.addEventListener("pointermove", (e) => {
    if (!drag) return;
    cam.yawOff = drag.yaw - (e.clientX - drag.x) * 0.006;
    cam.pitchOff = drag.pitch + (e.clientY - drag.y) * 0.004;
    requestDraw();
  });
  glCanvas.addEventListener("pointerup", () => (drag = null));
  glCanvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    cam.zoom = Math.max(0.08, Math.min(12, cam.zoom * Math.exp(e.deltaY * 0.001)));
    requestDraw();
  }, { passive: false });

  // ---------- frame ----------
  const SUN = v3.norm([0.45, -0.35, 0.82]);
  function fitCanvas(c) {
    const r = c.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(1, Math.round(r.width * dpr)), h = Math.max(1, Math.round(r.height * dpr));
    if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
    return { w, h, cssW: r.width, cssH: r.height, dpr };
  }
  function niceStep(span) {
    const raw = span / 8;
    const p = Math.pow(10, Math.floor(Math.log10(raw)));
    for (const m of [1, 2, 5, 10]) if (m * p >= raw) return m * p;
    return 10 * p;
  }

  function drawScene(smp) {
    const { w, h, cssW, cssH, dpr } = fitCanvas(glCanvas);
    fitCanvas(overlay);
    const octx = overlay.getContext("2d");
    octx.setTransform(dpr, 0, 0, dpr, 0, 0);
    octx.clearRect(0, 0, cssW, cssH);
    const view = currentView(smp);
    cam.last = view;
    if (!gl) return;
    const dist = v3.len(v3.sub(view.target, view.eye));
    const near = Math.max(0.05, Math.min(dist * 0.01, 2.0));
    const proj = M.persp((view.fov * Math.PI) / 180, w / h, near, 30000);
    const viewM = M.lookAt(view.eye, view.target, [0, 0, 1]);
    const vp = M.mul(proj, viewM);
    const fog = Math.max(2000, dist * 12);
    gl.viewport(0, 0, w, h);
    gl.clearColor(RGB.bg[0], RGB.bg[1], RGB.bg[2], 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.disable(gl.CULL_FACE);
    const i = smp.i;

    // Ground.
    const disp = DATA.dispersion;
    const ell = disp ? disp.summary.ellipse95 : null;
    {
      const g = P.ground;
      gl.useProgram(g.p);
      gl.uniformMatrix4fv(g.u.u_vp, false, vp);
      gl.uniform3fv(g.u.u_eye, view.eye);
      gl.uniform3fv(g.u.u_bg, RGB.bg);
      gl.uniform3fv(g.u.u_accent, RGB.accent);
      gl.uniform3fv(g.u.u_grid, [0.14, 0.15, 0.18]);
      gl.uniform3fv(g.u.u_ring, [0.3, 0.32, 0.37]);
      gl.uniform2fv(g.u.u_pad, [PAD[0], PAD[1]]);
      gl.uniform1f(g.u.u_padR, META.pad_radius || 5);
      gl.uniform1f(g.u.u_scale, niceStep(Math.max(20, view.eye[2] * 1.2, dist * 0.6)));
      gl.uniform1f(g.u.u_fog, fog);
      gl.uniform1f(g.u.u_hasEll, ell ? 1 : 0);
      if (ell) {
        gl.uniform4fv(g.u.u_ell, [ell.center[0], ell.center[1], Math.max(0.05, ell.semi_major), Math.max(0.05, ell.semi_minor)]);
        gl.uniform1f(g.u.u_ellAng, ell.angle);
        gl.uniform1f(g.u.u_cep95, disp.summary.miss.cep95);
      }
      const shadowStrength = 0.55 * Math.exp(-Math.max(0, smp.alt) / 25);
      gl.uniform3fv(g.u.u_shadow, [smp.pos[0], smp.pos[1], shadowStrength]);
      gl.bindVertexArray(buffers.ground.vao);
      gl.drawArrays(gl.TRIANGLES, 0, buffers.ground.count);
    }

    // Monte Carlo touchdown scatter.
    if (buffers.points && buffers.points.count > 0) {
      const p = P.point;
      gl.useProgram(p.p);
      gl.disable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.uniformMatrix4fv(p.u.u_vp, false, vp);
      gl.uniform1f(p.u.u_size, 5 * dpr);
      gl.uniform3fv(p.u.u_color, RGB.text);
      gl.bindVertexArray(buffers.points.vao);
      gl.drawArrays(gl.POINTS, 0, buffers.points.count);
      gl.disable(gl.BLEND);
      gl.enable(gl.DEPTH_TEST);
    }

    // Trajectory ribbons.
    const rib = P.ribbon;
    gl.useProgram(rib.p);
    gl.uniformMatrix4fv(rib.u.u_vp, false, vp);
    gl.uniform2fv(rib.u.u_res, [w, h]);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    const drawRibbon = (vao, a, b, color, widthPx, dash) => {
      if (b <= a) return;
      gl.uniform4fv(rib.u.u_color, color);
      gl.uniform1f(rib.u.u_width, widthPx * dpr);
      gl.uniform1f(rib.u.u_dash, dash || 0);
      gl.bindVertexArray(vao.vao);
      gl.drawArrays(gl.TRIANGLE_STRIP, 2 * a, 2 * (b - a + 1));
    };
    gl.depthMask(false);
    drawRibbon(buffers.truth, i, N - 1, [...RGB.muted, 0.35], 1.2);
    let plan = null;
    for (const p of DATA.plans) if (p.t <= state.t + 1e-9) plan = p; else break;
    if (plan && S.mode[i] === 0) {
      const pv = planVAO(plan);
      drawRibbon(pv, 0, plan.pos.length - 1, [...RGB.text, 0.55], 1.3, Math.max(1.5, dist * 0.02));
    }
    drawRibbon(buffers.est, 0, i, [...RGB.text, 0.5], 1.0, Math.max(0.6, dist * 0.008));
    drawRibbon(buffers.truth, 0, i, [...RGB.accent, 1.0], 2.6);
    gl.depthMask(true);
    gl.disable(gl.BLEND);

    // Vehicle.
    const toPx = (p) => {
      const c = M.apply(vp, p);
      const cw = vp[3] * p[0] + vp[7] * p[1] + vp[11] * p[2] + vp[15];
      return cw > 1e-6 ? { x: ((c[0] / cw) * 0.5 + 0.5) * cssW, y: (1 - ((c[1] / cw) * 0.5 + 0.5)) * cssH, w: cw } : null;
    };
    const pA = toPx(smp.pos), pB = toPx(v3.add(smp.pos, [0, 0, 1]));
    const pxPerM = pA && pB ? Math.hypot(pA.x - pB.x, pA.y - pB.y) : 0;
    const exaggeration = cam.preset === "pad" ? 1 : Math.max(1, 42 / Math.max(1e-6, pxPerM * L_BODY));
    $("scale-note").textContent = exaggeration > 1.05 ? `vehicle drawn ×${exaggeration.toFixed(0)}` : "";
    const k = exaggeration;
    const vehM = M.mul(M.mul(M.translate(smp.pos), M.quat(smp.q)), M.mul(M.scale([k, k, k]), M.translate([0, 0, -smp.com])));
    const mesh = P.mesh;
    gl.useProgram(mesh.p);
    gl.uniformMatrix4fv(mesh.u.u_vp, false, vp);
    gl.uniform3fv(mesh.u.u_sun, SUN);
    gl.uniform3fv(mesh.u.u_eye, view.eye);
    gl.uniform3fv(mesh.u.u_bg, RGB.bg);
    gl.uniform3fv(mesh.u.u_rim, RGB.accent);
    gl.uniform1f(mesh.u.u_fog, fog * 1.5);
    const drawMesh = (m, model, color, gloss) => {
      gl.uniformMatrix4fv(mesh.u.u_model, false, model);
      gl.uniform3fv(mesh.u.u_color, color);
      gl.uniform1f(mesh.u.u_gloss, gloss);
      gl.bindVertexArray(m.vao);
      gl.drawArrays(gl.TRIANGLES, 0, m.count);
    };
    const VB = buffers.veh;
    drawMesh(VB.body, vehM, [0.86, 0.87, 0.89], 0.5);
    drawMesh(VB.dark, vehM, [0.12, 0.13, 0.15], 0.25);
    // Gimbaled engine bell: rotate body -z onto the exhaust direction.
    const gxr = (smp.gx * Math.PI) / 180, gyr = (smp.gy * Math.PI) / 180;
    const d = [Math.sin(gxr) * Math.cos(gyr), Math.sin(gyr), Math.cos(gxr) * Math.cos(gyr)];
    const ax = v3.cross([0, 0, 1], d);
    const ang = Math.acos(Math.max(-1, Math.min(1, d[2])));
    const gimR = v3.len(ax) > 1e-9 ? M.rot(ax, ang) : M.ident();
    const bellM = M.mul(vehM, M.mul(M.translate([0, 0, G_ST]), gimR));
    drawMesh(VB.bell, bellM, [0.2, 0.21, 0.23], 0.9);
    // Legs deploy between 60 m and 25 m above the ground.
    const dep = Math.max(0, Math.min(1, (60 - Math.max(0, smp.alt)) / 35));
    const legAng = (8 + (138 - 8) * dep * dep * (3 - 2 * dep)) * (Math.PI / 180);
    for (let n = 0; n < 4; n++) {
      const a = (n * Math.PI) / 2 + Math.PI / 4;
      const hinge = M.mul(M.rot([0, 0, 1], a), M.translate([R_BODY + 0.05, 0, TUBE0 + 0.7]));
      drawMesh(VB.leg, M.mul(vehM, M.mul(hinge, M.rot([0, 1, 0], legAng))), [0.42, 0.44, 0.48], 0.35);
    }

    // Additive effects: plume and RCS puffs.
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE);
    gl.depthMask(false);
    const tnow = performance.now() / 1000;
    if (smp.throttle > 0.01 && S.mode[i] !== 2) {
      const L = 2.5 + 9 * smp.throttle;
      const wid = 0.8 + 0.5 * smp.throttle;
      const plumeM = M.mul(bellM, M.mul(M.translate([0, 0, -G_ST]), M.scale([wid, wid, L])));
      const pl = P.plume;
      gl.useProgram(pl.p);
      gl.uniformMatrix4fv(pl.u.u_vp, false, vp);
      gl.uniformMatrix4fv(pl.u.u_model, false, plumeM);
      gl.uniform3fv(pl.u.u_accent, RGB.accent);
      gl.uniform1f(pl.u.u_time, tnow);
      gl.uniform1f(pl.u.u_int, 0.16 + 0.12 * smp.throttle);
      gl.bindVertexArray(VB.plume.vao);
      gl.drawArrays(gl.TRIANGLES, 0, VB.plume.count);
      const coreM = M.mul(plumeM, M.scale([0.45, 0.45, 0.55]));
      gl.uniformMatrix4fv(pl.u.u_model, false, coreM);
      gl.uniform1f(pl.u.u_int, 0.35 + 0.3 * smp.throttle);
      gl.drawArrays(gl.TRIANGLES, 0, VB.plume.count);
    }
    const B = (() => {
      const vm = viewM;
      return { right: [vm[0], vm[4], vm[8]], up: [vm[1], vm[5], vm[9]] };
    })();
    const sprite = (pos, size, color, intensity) => {
      const sp = P.sprite;
      gl.useProgram(sp.p);
      gl.uniformMatrix4fv(sp.u.u_vp, false, vp);
      gl.uniform3fv(sp.u.u_center, pos);
      gl.uniform3fv(sp.u.u_right, B.right);
      gl.uniform3fv(sp.u.u_up, B.up);
      gl.uniform1f(sp.u.u_size, size);
      gl.uniform3fv(sp.u.u_color, color);
      gl.uniform1f(sp.u.u_int, intensity);
      gl.bindVertexArray(buffers.sprite.vao);
      gl.drawArrays(gl.TRIANGLES, 0, 6);
    };
    const bodyToWorld = (p) => M.apply(vehM, p);
    if (smp.throttle > 0.01 && S.mode[i] !== 2) {
      sprite(M.apply(bellM, [0, 0, -G_ST - 0.6]), 2.2 * k, RGB.accent, 0.35 + 0.35 * smp.throttle);
    }
    // RCS: torque about +y pushes the top towards +x, venting gas towards -x; about +x vents towards +y.
    const puff = (side, tau, max) => {
      const f = Math.min(1, Math.abs(tau) / max);
      if (f < 0.08) return;
      const dir = v3.scl(side, Math.sign(tau));
      const st = L_BODY - 1.2;
      const at = bodyToWorld([dir[0] * (R_BODY + 0.4), dir[1] * (R_BODY + 0.4), st]);
      sprite(at, (0.5 + 0.9 * f) * k, [0.9, 0.92, 0.95], 0.22 * f);
    };
    puff([-1, 0, 0], smp.rcs[1], RCS_MAX[1]);
    puff([0, 1, 0], smp.rcs[0], RCS_MAX[0]);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    gl.bindVertexArray(null);

    // ---------- overlay labels (range rings), no overlaps ----------
    octx.font = `500 10.5px ${cssv("--mono")}`;
    octx.textBaseline = "middle";
    const placed = [];
    const fits = (x, y, wd, ht) => {
      if (x < 8 || y < 52 || x + wd > cssW - 8 || y + ht > cssH - 130) return false;
      for (const b of placed) if (x < b.x + b.w + 6 && x + wd + 6 > b.x && y < b.y + b.h + 4 && y + ht + 4 > b.y) return false;
      placed.push({ x, y, w: wd, h: ht });
      return true;
    };
    const right = B.right;
    const rightH = v3.norm([right[0], right[1], 0]);
    for (const [R, label] of [[META.pad_radius || 5, "PAD"], [10, "10 m"], [25, "25 m"], [50, "50 m"], [100, "100 m"], [250, "250 m"]]) {
      const pt = toPx([PAD[0] + rightH[0] * R, PAD[1] + rightH[1] * R, 0]);
      const c0 = toPx([PAD[0], PAD[1], 0]);
      if (!pt || !c0) continue;
      if (Math.hypot(pt.x - c0.x, pt.y - c0.y) < 26) continue;
      const tw = octx.measureText(label).width;
      if (!fits(pt.x + 4, pt.y - 7, tw, 14)) continue;
      octx.fillStyle = label === "PAD" ? C.accent : C.dim;
      octx.fillText(label, pt.x + 4, pt.y);
    }
  }

  // ---------- dispersion panel (2D) ----------
  const dispCanvas = $("dispersion");
  function fit2d(c) {
    const { cssW, cssH, dpr } = fitCanvas(c);
    const ctx = c.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w: cssW, h: cssH };
  }
  function drawDispersion() {
    const { ctx, w, h } = fit2d(dispCanvas);
    ctx.fillStyle = C.panel;
    ctx.fillRect(0, 0, w, h);
    const d = DATA.dispersion;
    const sum = DATA.summary || {};
    const mine = sum.touchdown_pos && Number.isFinite(sum.touchdown_pos[0]) ? sum.touchdown_pos : null;
    const padR = META.pad_radius || 5;
    let half = padR * 1.25;
    let e = null, cep50 = null, cep95 = null;
    if (d) {
      // Zoom to the touchdown cloud (the pad circle may extend past the view).
      e = d.summary.ellipse95;
      cep50 = d.summary.miss.cep50;
      cep95 = d.summary.miss.cep95;
      half = Math.max(0.5, cep95 * 2.6, (Math.abs(e.center[0]) + e.semi_major) * 1.6, (Math.abs(e.center[1]) + e.semi_major) * 1.6);
    }
    if (mine) half = Math.max(half, Math.abs(mine[0] - PAD[0]) * 1.25, Math.abs(mine[1] - PAD[1]) * 1.25);
    const m = 22;
    const sc = (Math.min(w, h) - 2 * m) / (2 * half);
    const X = (x) => w / 2 + (x - PAD[0]) * sc;
    const Y = (y) => h / 2 - (y - PAD[1]) * sc;
    const step = niceStep(2 * half);
    ctx.lineWidth = 1;
    ctx.font = `10px ${cssv("--mono")}`;
    ctx.textAlign = "center";
    for (let v = -Math.floor(half / step) * step; v <= half + 1e-9; v += step) {
      ctx.strokeStyle = Math.abs(v) < 1e-9 ? C.dim : C.line;
      ctx.beginPath(); ctx.moveTo(X(PAD[0] + v), m / 2); ctx.lineTo(X(PAD[0] + v), h - m); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(m / 2, Y(PAD[1] + v)); ctx.lineTo(w - m / 2, Y(PAD[1] + v)); ctx.stroke();
      if (Math.abs(v) > 1e-9) {
        ctx.fillStyle = C.dim;
        ctx.fillText(`${+v.toFixed(2)}`, X(PAD[0] + v), h - 8);
      }
    }
    ctx.textAlign = "left";
    ctx.fillStyle = C.dim;
    ctx.fillText("E [m]", w - 40, h / 2 - 8);
    ctx.fillText("N", w / 2 + 5, 12);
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
        ctx.arc(x, y, 1.8, 0, 2 * Math.PI);
        if (p[2]) { ctx.fillStyle = "rgba(232,234,237,0.5)"; ctx.fill(); }
        else { ctx.strokeStyle = C.text; ctx.lineWidth = 1; ctx.stroke(); }
      }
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
      ctx.moveTo(x - 5, y - 5); ctx.lineTo(x + 5, y + 5);
      ctx.moveTo(x - 5, y + 5); ctx.lineTo(x + 5, y - 5);
      ctx.stroke();
    }
    const legend = [];
    if (d) {
      legend.push(`<span><b>—</b> 95% ellipse</span>`);
      legend.push(`<span>● success ○ failed</span>`);
      legend.push(`<span>··· CEP50 ${fmt(cep50, 2)} m</span>`);
      legend.push(`<span>- - CEP95 ${fmt(cep95, 2)} m</span>`);
      legend.push(`<span>pad r = ${padR} m</span>`);
      legend.push(`<span>${off ? `${off} beyond view` : `${d.points.length} touchdowns`}</span>`);
    } else {
      legend.push("<span>no --dispersion report loaded</span>");
    }
    if (mine) legend.push(`<span><b>×</b> this flight</span>`);
    $("disp-legend").innerHTML = legend.join("");
  }

  // ---------- telemetry plots (2D) ----------
  const sloshMag = S.slosh_x.map((x, k) => Math.hypot(x, S.slosh_y[k]));
  const plotDefs = [
    { name: "Altitude", series: [{ y: S.alt, color: C.accent }], val: (i) => fmt(S.alt[i], 1) + " m" },
    { name: "Velocity · vertical / horizontal", series: [{ y: S.vz, color: C.accent }, { y: S.vh, color: C.muted }], val: (i) => `${fmt(S.vz[i], 1)} / ${fmt(S.vh[i], 2)}` },
    { name: "Throttle · η", series: [{ y: S.throttle, color: C.accent }, { y: S.eta, color: C.muted }], range: [0, 1.1], val: (i) => `${fmt(100 * S.throttle[i], 0)}% · ${fmt(S.eta[i], 2)}` },
    {
      name: "Gimbal x / y (dashed cmd)",
      series: [
        { y: S.gx_cmd, color: C.accent, dash: [2, 2], alpha: 0.45 },
        { y: S.gy_cmd, color: C.muted, dash: [2, 2], alpha: 0.45 },
        { y: S.gx, color: C.accent },
        { y: S.gy, color: C.muted },
      ],
      symmetric: true,
      val: (i) => `${fmt(S.gx[i], 2)}° / ${fmt(S.gy[i], 2)}°`,
    },
    { name: "Propellant", series: [{ y: S.prop, color: C.accent }], val: (i) => fmt(S.prop[i], 1) + " kg" },
    { name: "Slosh amplitude", series: [{ y: sloshMag, color: C.accent }], range: [0, null], val: (i) => fmt(sloshMag[i], 1) + " cm" },
    { name: "RCS torque x / y", series: [{ y: S.rcs_x, color: C.accent }, { y: S.rcs_y, color: C.muted }], symmetric: true, val: (i) => `${fmt(S.rcs_x[i], 0)} / ${fmt(S.rcs_y[i], 0)} N·m` },
    { name: "Mode · fault flags", strip: true, val: (i) => (MODE_LABEL[DATA.modes[S.mode[i]]] || "").toLowerCase() },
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
  const PL = 30;
  const xOf = (t, w) => PL + ((t - t0) / (tEnd - t0)) * (w - PL - 4);
  function renderPlotStatic(p, w, h, dpr) {
    const off = document.createElement("canvas");
    off.width = Math.round(w * dpr);
    off.height = Math.round(h * dpr);
    const ctx = off.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.font = `9.5px ${cssv("--mono")}`;
    ctx.textBaseline = "middle";
    if (p.strip) {
      const rows = 1 + DATA.fault_names.length;
      const rh = (h - 4) / rows;
      const shades = [C.dim, C.muted, C.text, C.accent];
      for (let i = 1; i < N; i++) {
        const x0 = xOf(S.t[i - 1], w), x1 = xOf(S.t[i], w) + 0.5;
        ctx.fillStyle = shades[S.mode[i]];
        ctx.fillRect(x0, 2, x1 - x0, rh * 1.6 - 2);
        for (let k = 0; k < DATA.fault_names.length; k++) {
          if (S.faults[i] & (1 << k)) {
            ctx.fillStyle = C.accent;
            ctx.fillRect(x0, 2 + (k + 1.6) * rh * 0.92, x1 - x0, rh * 0.5);
          }
        }
      }
      ctx.fillStyle = C.line;
      for (let k = 0; k < DATA.fault_names.length; k++) ctx.fillRect(PL, 2 + (k + 1.6) * rh * 0.92 + rh * 0.25, w - PL - 4, 0.5);
      ctx.fillStyle = C.dim;
      ctx.fillText("mode", 0, 2 + rh * 0.8);
      ctx.fillText("flags", 0, h * 0.62);
      return off;
    }
    let lo = Infinity, hi = -Infinity;
    for (const s of p.series) for (const v of s.y) { if (v < lo) lo = v; if (v > hi) hi = v; }
    if (p.range) {
      if (p.range[0] !== null) lo = p.range[0];
      if (p.range[1] !== null) hi = p.range[1];
    }
    if (p.symmetric) { const a = Math.max(Math.abs(lo), Math.abs(hi), 0.5); lo = -a; hi = a; }
    if (hi - lo < 1e-9) { hi += 1; lo -= 1; }
    const pad = (hi - lo) * 0.1;
    lo -= pad; hi += pad;
    const Y = (v) => 3 + (1 - (v - lo) / (hi - lo)) * (h - 6);
    const ticks = [lo + pad, hi - pad];
    for (const v of ticks) {
      ctx.strokeStyle = C.line;
      ctx.beginPath(); ctx.moveTo(PL, Y(v)); ctx.lineTo(w - 4, Y(v)); ctx.stroke();
      ctx.fillStyle = C.dim;
      const a = Math.abs(v);
      ctx.fillText(a >= 1000 ? (v / 1000).toFixed(1) + "k" : a >= 100 ? v.toFixed(0) : v.toFixed(a >= 10 ? 0 : 1), 0, Y(v));
    }
    if (lo < 0 && hi > 0) { ctx.strokeStyle = C.dim; ctx.beginPath(); ctx.moveTo(PL, Y(0)); ctx.lineTo(w - 4, Y(0)); ctx.stroke(); }
    ctx.lineJoin = "round";
    for (const s of p.series) {
      ctx.strokeStyle = s.color;
      ctx.globalAlpha = s.alpha || 1;
      ctx.setLineDash(s.dash || []);
      ctx.lineWidth = 1.25;
      ctx.beginPath();
      // Min/max decimation per pixel column keeps spikes visible and lines crisp.
      const cols = Math.max(1, Math.floor((w - PL - 4) * dpr));
      let started = false;
      for (let c = 0; c < cols; c++) {
        const ia = Math.floor((c / cols) * N), ib = Math.max(ia + 1, Math.floor(((c + 1) / cols) * N));
        let mn = Infinity, mx = -Infinity;
        for (let i = ia; i < Math.min(ib, N); i++) { mn = Math.min(mn, s.y[i]); mx = Math.max(mx, s.y[i]); }
        const x = xOf(S.t[Math.min(ia, N - 1)], w);
        if (!started) { ctx.moveTo(x, Y(mn)); started = true; } else ctx.lineTo(x, Y(mn));
        if (mx !== mn) ctx.lineTo(x, Y(mx));
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1;
    }
    return off;
  }
  function drawPlots(i) {
    for (const p of plotDefs) {
      const { cssW: w, cssH: h, dpr } = fitCanvas(p.canvas);
      const ctx = p.canvas.getContext("2d");
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      if (!p.cache || p.cache.w !== w || p.cache.h !== h || p.cache.dpr !== dpr) p.cache = { img: renderPlotStatic(p, w, h, dpr), w, h, dpr };
      ctx.clearRect(0, 0, w, h);
      ctx.drawImage(p.cache.img, 0, 0, w, h);
      if (DATA.events && DATA.events.length) {
        for (const ev of DATA.events) {
          const ex = Math.round(xOf(ev.t, w)) + 0.5;
          const isFault = ev.kind === "fault_injected";
          ctx.strokeStyle = isFault ? "rgba(239,68,68,0.85)" : "rgba(34,197,94,0.85)";
          ctx.lineWidth = 1;
          ctx.setLineDash([3, 2]);
          ctx.beginPath(); ctx.moveTo(ex, 0); ctx.lineTo(ex, h); ctx.stroke();
          ctx.setLineDash([]);
          if (p.strip && ev.label) {
            ctx.fillStyle = isFault ? "#ef4444" : "#22c55e";
            ctx.font = "600 8px ui-monospace, SFMono-Regular, monospace";
            ctx.fillText(ev.label, Math.min(ex + 3, w - 58), isFault ? 9 : h - 3);
          }
        }
      }
      const x = xOf(S.t[i], w);
      ctx.fillStyle = "rgba(15,17,21,0.55)";
      ctx.fillRect(x, 0, w - 4 - x, h);
      ctx.strokeStyle = C.text;
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(Math.round(x) + 0.5, 0); ctx.lineTo(Math.round(x) + 0.5, h); ctx.stroke();
      p.valEl.textContent = p.val(i);
    }
  }

  // ---------- timeline and loop ----------
  const scrub = $("scrub");
  const playBtn = $("play");
  let last = performance.now();
  let pending = false;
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
    if (e.target.tagName === "SELECT" || e.target.tagName === "INPUT") return;
    if (e.code === "Space") { e.preventDefault(); setPlaying(!state.playing); }
    if (e.code === "ArrowRight") { state.t = Math.min(tEnd, state.t + 1); requestDraw(); }
    if (e.code === "ArrowLeft") { state.t = Math.max(t0, state.t - 1); requestDraw(); }
  });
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
    const smp = sampleAt(state.t);
    scrub.value = String(Math.round(((state.t - t0) / (tEnd - t0)) * 1000));
    $("clock").textContent = `T+${fmt(state.t - t0, 2)} / ${fmt(tEnd - t0, 2)} s`;
    renderHud(smp);
    drawScene(smp);
    drawPlots(smp.i);
    if (state.playing || cam.trans || cam.preset === "orbit") requestDraw();
  }
  window.addEventListener("resize", () => { drawDispersion(); requestDraw(); });

  // Initial state from the URL hash, e.g. #t=20&cam=pad&play
  const params = new URLSearchParams(location.hash.slice(1));
  if (params.has("t")) state.t = Math.max(t0, Math.min(tEnd, t0 + (parseFloat(params.get("t")) || 0)));
  if (params.has("speed")) state.speed = parseFloat(params.get("speed")) || 1;
  setCam(params.get("cam") || "follow");
  cam.trans = null;
  if (params.has("zoom")) cam.zoom = parseFloat(params.get("zoom")) || 1;
  drawDispersion();
  requestDraw();
  if (params.has("play")) setPlaying(true);
  window.__viewerReady = true;
})();
