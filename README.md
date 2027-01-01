# rocket-sim

A pure-Rust, portable powered-descent (rocket landing) stack:

- a variable-mass 6-DOF plant: moving CoM, centre-of-pressure aerodynamics, jet
  damping, coupled propellant slosh, wind shear, actuators and noisy sensors,
- `no_std`, allocation-free 100 Hz flight software: an EKF, G-FOLD convex guidance
  solved on board by a fixed-size interior-point SOCP solver, thrust-vector control
  and fault handling,
- a deterministic closed-loop harness with a multi-core Monte Carlo campaign,
- a dark-mode 3D replay viewer for flight logs and landing dispersion.

There is no platform-specific code. Dependencies are `libm` (portable math, also
used for bit-identical results across platforms), `rayon`, and `serde`/`serde_json`.

## Quick start

```sh
cargo test --workspace

# One flight (nominal; or --fault derate|stuck|dropout, or --dispersed INDEX)
cargo run --release -p sim-runner -- single --seed 42 --out results/flight.jsonl

# 1,000 dispersed runs on all cores
cargo run --release -p sim-runner -- monte-carlo --runs 1000 --seed 42 --out results/

# Replay viewer: prints a localhost URL to open in a browser
cargo run --release -p viewer -- results/flight.jsonl --dispersion results/monte_carlo.json

# Headless viewer check: validate the logs, build the page, exit 0
cargo run --release -p viewer -- results/flight.jsonl --dispersion results/monte_carlo.json --check
```

`viewer --export page.html` writes the same self-contained page to a file that
opens without a server.

![Viewer following the vehicle through the braking burn](docs/viewer.png)

![Viewer overview of the full descent](docs/viewer-overview.png)

![Pad camera just before touchdown, legs deployed](docs/viewer-pad.png)

## Workspace layout

| crate | role |
|---|---|
| `crates/math3d` | `no_std` `Vec3` / `Mat3` / `Quat` shared by plant and flight software (all transcendental functions via `libm`) |
| `crates/physics-plant` | variable-mass 6-DOF dynamics (moving CoM, CP aerodynamics, jet damping, two-axis slosh), RK4, ISA atmosphere, wind shear, TVC gimbal, engine, RCS, touchdown detection, sensors including a magnetometer, seeded PRNG |
| `crates/flight-computer` | `#![no_std]` flight software: EKF, G-FOLD guidance, SOCP solver, TVC/attitude control, fault detection, mode logic |
| `crates/sim-runner` | closed loop, scenarios and dispersions, JSON-lines telemetry, Monte Carlo, metrics, CLI |
| `crates/viewer` | replay viewer: validates sim-runner output and serves a self-contained web page from a std-only HTTP server |
| `crates/supervisor` | Linux/POSIX out-of-process flight-computer node (`fc-node`), watchdog supervisor (`fc-supervisor`), CRC-32 binary link protocol, double-buffered `/dev/shm` checkpoint store, and mmap atomic heartbeat |

`math3d` is a small fourth crate so the plant and the flight software share one
vetted quaternion implementation without either depending on the other.

## Frames and conventions

- **World frame: ENU** (x East, y North, z Up), origin at the landing pad centre on
  the ground. Flat, non-rotating Earth with gravity `(0, 0, -9.80665)` m/s².
- **Body frame:** +z along the vehicle axis toward the nose. At zero gimbal the
  engine thrusts along body +z.
- **Attitude:** scalar-first Hamilton quaternion `[w, x, y, z]` rotating body
  vectors into the world frame.
- **Body stations:** axial positions are measured in metres along body +z from
  the landing-gear plane (station 0). The nozzle exit is at station 0, the gimbal
  pivot at 0.5, the tank spans 1.2–4.2, the dry CoM is at 3.8 and the centre of
  pressure at 4.6.
- **Position** is the CoM of the rigid body (everything except the slosh mass).
  Its station moves from ≈ 3.53 m (full) to 3.8 m (dry) as propellant burns.
  Touchdown is the instant the gear point (station 0) reaches z = 0.
- **Gimbal angles:** axis 0 tilts thrust toward body +x, axis 1 toward body +y.
  The thrust direction is `(sin gx cos gy, sin gy, cos gx cos gy)`, applied at the
  gimbal pivot.

## Plant (`physics-plant`)

**State:** rigid-CoM position and velocity (world), attitude quaternion, body
rate, propellant mass, and the slosh-mass displacement and velocity `d, ḋ`
(body x/y). Integration is classical RK4 with 1 ms substeps (10 per 10 ms
control period), with actuator states held per substep and the quaternion
renormalized every step.

Lever arms are taken from the live rigid CoM station `z_r`: `r_x = (0, 0, z_x − z_r)`.

```
translation   m_r a = R(q) (F_T + F_A + F_S) + m_r g
rotation      I ω̇ = τ − ω × (I ω) − İ ω − ṁ_e r_e × (ω × r_e)
              τ   = r_g × F_T + r_cp × F_A + r_s × F_S + τ_RCS
kinematics    q̇ = ½ q ⊗ (0, ω),   ṁ_p = −T / (Isp g0)
slosh         d̈ = −F_lat / m_s − f_lat − [ω̇ × p + ω × (ω × p) + 2 ω × ḋ]_lat
              F_lat = k d + c ḋ,  k = m_s ω_s²,  c = 2 ζ m_s ω_s,  p = r_s + d
```

- **Moving CoM and inertia.** The dry structure is a solid cylinder (r 0.9 m,
  L 8 m, CoM at station 3.8). The liquid fills the tank from the bottom (r 0.85 m,
  height `h = 3 m · m_p / 520 kg`). Inertia is computed about the live rigid CoM
  with parallel-axis terms, so both the CoM station and the inertia change as
  propellant burns.
- **Thrust torque** uses the live lever arm from the gimbal pivot to the CoM:
  `r_g × F_T`, with `r_g = (0, 0, z_gimbal − z_r)`. The arm grows from about 3.0 m
  to 3.3 m during the burn.
- **Aerodynamics at the centre of pressure.** The air-relative velocity of the CP
  is `v_air = Rᵀ(v − w) + ω × r_cp`, which includes the pitch-damping term. The
  force is
  `F_A = −½ ρ |v_air| (C_A A · v_air,z e_z + C_Nα A · v_air,lat)`, i.e. axial drag
  plus a normal force `q A C_Nα sin α`, with C_A A = 1.6 m² and C_Nα A = 1.5 m²/rad.
  The aero torque is `(r_cp − r_com) × F_A`. With the CP 1 m above the CoM the
  vehicle is weakly stable flying engine-first.
- **Variable-mass rotational dynamics.** This follows Thomson (1966) and Eke &
  Mao (2002). `İ = (∂I/∂m_p) ṁ_p` is the inertia rate from propellant depletion.
  `ṁ_e r_e × (ω × r_e)` is the jet-damping torque of the exhaust leaving at the
  nozzle exit `r_e`, which damps pitch and yaw with coefficient `ṁ_e |r_e|²`.
  The Coriolis force of the CoM's motion inside the body (≈ 1 cm/s) is neglected.
- **Slosh: equivalent spring-mass model of the first lateral mode.** The
  cylindrical-tank relations (Abramson, NASA SP-106) are
  - `m_s / m_p = 2R / (ξ(ξ² − 1) h) · tanh(ξh/R)`, with ξ = 1.841, capped at 0.8;
  - `ω_s² = (ξ f_axial / R) tanh(ξh/R)`, about 0.75 Hz at 1 g;
  - ζ = 0.03 (baffled tank).

  The slosh mass sits `R/ξ` below the free surface (or at mid-depth if the liquid
  is shallower). The rest of the liquid is rigid, placed so the propellant CoM is
  unchanged with the slosh mass at rest. The rigid body and the slosh mass are two
  bodies: the spring/damper force `F_lat` acts on the tank, and the axial
  constraint force `N` (solved in closed form) makes the tank carry the slosh mass.
  The vehicle therefore still accelerates as its total mass axially, and the IMU
  at the rigid CoM measures `f = (F_T + F_A + F_S) / m_r`.
  The linear model holds for small excursions, so a tank wall limits the slosh
  mass to 0.6 m from neutral (inelastic contact). Without it, the centrifugal
  load in a tumbling, already-lost vehicle drove the displacement and then the
  integration unbounded.
- **Atmosphere and wind.** ISA troposphere (lapse 6.5 K/km) with an isothermal
  layer to 20 km. Wind is power-law shear `|w|(z) = w10 (z / 10 m)^α`,
  horizontal, with per-run random speed, heading and exponent.
- **Engine:** 40 kN, Isp 260 s, throttle 0.3–1.0, first-order lag (80 ms).
  Derating or cluster engine-out scales thrust at every throttle by `η`.
- **TVC gimbal:** ±8°, 25 °/s slew limit, 40 ms first-order servo; an axis can
  stick at its current angle.
- **RCS:** saturating torque, ±1500 N·m pitch/yaw, ±300 N·m roll.
- **Touchdown:** linear interpolation of time and the full state (including
  slosh) inside the substep where the gear point crosses z = 0.
- **Sensors:**

  | sensor | rate | noise (1σ) |
  |---|---|---|
  | IMU specific force at the rigid CoM (body), averaged over the period | 100 Hz | 0.03 m/s² |
  | IMU gyro (body), constant per-run bias | 100 Hz | 0.001 rad/s, bias σ 0.002 rad/s |
  | radar altimeter (CoM height, ≤ 2.5 km) | 20 Hz | 0.3 m |
  | GNSS position / velocity | 5 Hz | 0.8/0.8/1.2 m, 0.05 m/s |
  | magnetometer (unit field direction, body; 62° dip) | 10 Hz | 0.005 per axis |
  | gimbal resolvers | 100 Hz | 0.0002 rad |
  | leg contact switches | 100 Hz | – |

  Each sensor can drop out over scheduled windows. Noise comes from a seeded
  xoshiro256** generator (splitmix64 seeding, Box–Muller with `libm`), so the
  stream is identical on every platform.

Vehicle: dry mass 1500 kg, 500 kg propellant, so T/W is about 2.0 at ignition.

## Flight computer (`flight-computer`)

`FlightComputer::tick(&SensorFrame) -> FcOutput` runs every 10 ms. The crate is
`#![no_std]` and every buffer is fixed-size, including the SOCP workspace
(≈ 330 KB inside the `FlightComputer` struct). `tick` never allocates and does at
most one SOCP solve. The flight software models the moving CoM (gimbal lever arm,
inertia, touchdown CoM height) from the nominal geometry. It does not know about
slosh, wind or the CP normal force; the feedback loops absorb those.

### Navigation: error-state EKF

- **Nominal state:** position, velocity, attitude quaternion, gyro bias.
  **Error state (12):** `[δp, δv, δθ, δb_g]`, with the attitude error in body axes
  (`q = q̂ ⊗ exp(δθ)`).
- **Propagation:** IMU specific force rotated to world plus gravity integrates
  velocity and position; the bias-corrected gyro integrates attitude.
  Covariance uses `Φ = I + F dt`.
- **Updates:** GNSS position and velocity, the altimeter and the magnetometer are
  applied as sequential scalar updates (no matrix inversion), each behind a 5σ
  innovation gate.
- **Magnetometer:** it measures `m_b = Rᵀ m_w`, with
  `∂m_b/∂δθ = [m_b ×]`. Accelerometer aiding cannot observe heading (rotation
  about the near-vertical thrust axis); the magnetometer can.
- **Heading uncertainty** is reported as `σ_ψ = √(bᵀ P_θθ b)`, with
  `b = Rᵀ e_z`. On the nominal flight it falls from 0.52° to 0.11°; a unit test
  shows that without the magnetometer the heading error stays at its initial 3°.
- **Dropouts:** a missing measurement just skips its update while covariance
  keeps growing. A missing IMU sample holds the last one with inflated process
  noise. Staleness and covariance feed the health flags.

### Guidance: G-FOLD by lossless convexification

The minimum-fuel powered-descent problem of Açıkmeşe & Ploen (2007) and
Blackmore et al. (2010), after the change of variables `z = ln m`, `u = T/m`,
`σ = Γ/m`, discretized with N = 30 zero-order-hold intervals (`dt = tf/N`, exact
discrete dynamics):

```
minimize   dt Σσ_k  +  w_tilt dt Σ(σ_k − u_z,k)  +  w_e Σ|e|
subject to v_{k+1} = v_k + dt (u_k + g + a_d,k)
           r_{k+1} = r_k + dt v_k + dt²/2 (u_k + g + a_d,k)
           z_{k+1} = z_k − α dt σ_k                       α = 1/(Isp g0)
           ‖u_k‖ ≤ σ_k                                    (relaxed thrust magnitude)
           σ_k ≤ ρ2 e^{−z0_k} (1 − δ_k)                   δ_k = z_k − z0_k,
           σ_k ≥ ρ1 e^{−z0_k} (1 − δ_k + δ_k²/2)           z0_k = ln(m0 − α ρ2 t_k)
           u_z,k ≥ cos(θ_k) σ_k                           (θ = 20°, last 5 nodes 3°)
           ‖r_k,xy − apex_xy‖ tan(45°) ≤ r_k,z − apex_z   (glide slope)
           ‖v_k‖ ≤ 100 m/s
           z_N ≥ ln m_dry
           r_0, v_0, z_0 = EKF state and mass estimate
           r_N = gate + e_r,  v_N = (0, 0, −4) + e_v      (elastic terminal condition)
```

- **Thrust bounds.** `z0_k` is the lowest reachable log-mass, so `δ_k ≥ 0`. The
  first-order upper bound is conservative because `e^{−δ} ≥ 1 − δ`. The
  second-order lower bound is conservative because `e^{−δ} ≤ 1 − δ + δ²/2` for
  `δ ≥ 0`, so the physical thrust `σ·m` never drops below ρ1. Tests check this to
  a relative tolerance of 1e-5. The lower bound is written as the rotated cone
  `‖(δ, t − q)‖ ≤ t + q`, with `t = σ − a(1 − δ)`, `a = ρ1 e^{−z0}`,
  `q = 1/(2a)`. The planner bounds `ρ1 = 1.1 · T_min` and `ρ2 = 0.85 · T_max`
  keep margin above the engine's limits for control.
- **Drag feedforward.** `a_d,k` is a known acceleration per interval: still-air
  drag, `−½ρ C_A A |v| v / m`, evaluated at the midpoint of each interval along a
  straight-line reference (velocity linear from the current state to the gate
  velocity over the candidate `tf`, mass at the mean planner thrust). It enters
  only the free response, so the program stays convex and exact in `u`. An
  earlier variant sampled drag from the previous plan; that coupled successive
  replans and made the minimum-thrust coast flip between equal-fuel families, so
  the profile now depends only on the snapshot and `tf`.
- **Terminal pointing.** The last five intervals (about 1.5 s) use a 3° pointing
  cone, so the vehicle reaches the terminal gate upright instead of still tilted
  for horizontal braking.
- **Terminal condition.** It is made elastic with an exact L1 penalty, so every
  time of flight gives a solvable program. A candidate counts as feasible only
  when the slack `Σ|e|` is below 0.05.
- **Tilt regularizer** (`w_tilt = 3`). Along forced minimum-thrust arcs, thrust
  direction costs no fuel, so the min-fuel problem is degenerate and successive
  replans flip between equal-fuel solutions. `σ − u_z ≈ σθ²/2` selects the most
  vertical one and keeps the attitude command smooth. It cuts mean gimbal
  deflection on the nominal flight from 1.3° to 0.7°, at a cost of about 30 kg of
  propellant compared with `w_tilt = 1`.
- **Condensed form.** States are eliminated, leaving `4N + 12 = 132` variables
  and 493 cone rows: 73 linear rows and 120 second-order cones (thrust magnitude,
  lower thrust bound, glide slope and speed at every node). Relaxation tightness
  (`‖u‖ = σ`), every constraint, and the analytic Δv for a fixed-time vertical
  descent are checked in tests. At the optimal tf, a vertical descent comes out
  min-then-max bang-bang, as Pontryagin's principle predicts.

**Solver** (`socp.rs`): a primal-dual interior-point method for
`min cᵀx  s.t.  Gx + s = h, s ∈ K, Ax = b`, using the CVXOPT `coneqp`
formulation.

- **Iteration:** Mehrotra predictor-corrector with Nesterov–Todd scaling,
  started from the least-squares initial point.
- **Linear algebra:** each iteration forms `H = Gᵀ W⁻² G`, factors it with
  Cholesky, eliminates the six equalities through a Schur complement and applies
  one step of iterative refinement.
- **Prefix cones.** Glide-slope and speed cones are "prefix" blocks: each row is
  `(α + βj)` on columns `j < k` of one control component. `Gx`, `Gᵀz` and their
  share of `H` are then formed with prefix and suffix sums in O(N) and O(N²)
  instead of O(N²) and O(N³).
- **Infeasibility:** detected from approximate certificates.
- **Determinism:** all storage is compile-time sized, and reductions use a fixed
  summation order.
- **Cost:** a solve takes ≈ 16–17 iterations, ≈ 3–4 ms on an Apple M4 Pro core.

**Time of flight** is found by golden-section search on the penalized cost, one
SOCP solve per control tick so per-tick cost stays bounded:

- **First plan:** 12 solves over [5 s, min(60 s, burn-limited)].
- **Replans:** every 0.5 s (2 Hz), 5 solves within ±max(1 s, 0.15 t_go) of the
  current time-to-go.
- **Wide search:** the full range is searched again after a failed cycle, a
  thrust derating or a stuck gimbal.

The best feasible candidate becomes the plan, referenced to the time of the state
snapshot. A cycle with no feasible candidate keeps the previous plan and raises
`guidance_fallback`. Between solves the plan is interpolated exactly within each
hold interval.

**Smooth replans:** for 0.4 s after a new plan is adopted, the reference
position, velocity and thrust acceleration blend from the replaced plan to the
new one with a smoothstep weight, so successive min-fuel solutions (whose
bang-bang switch times move slightly) no longer step the throttle or attitude
command.

### Control

- **Translation:** `a_cmd = u_ref + 0.15 (r_ref − r̂) + 0.6 (v_ref − v̂)`, giving
  the thrust vector `m̂ a_cmd`. It is limited to a 25° tilt cone and the available
  thrust range, then its direction is slewed at ≤ 15 °/s.
- **Attitude:** a cascaded loop (attitude error → rate command → angular
  acceleration) aligns body +z with the thrust vector and damps roll.
- **Allocation:** the torque demand goes to the gimbal through the inverse of
  the TVC torque map, using the mass-dependent lever arm. The RCS supplies whatever the gimbal is not delivering at
  its measured angle (lag, saturation, a stuck axis) plus all of roll.
- **Throttle:** `|T| / (η̂ T_max)`, clamped to [0.3, 1].

### Fault detection, modes and aborts

- **Thrust efficiency `η̂`.** Axial specific force times estimated mass, minus
  modelled drag, divided by the engine-model thrust, low-pass filtered. Below
  0.92 for 0.4 s it declares `thrust_derated`. Guidance bounds and throttle
  mapping use `η̂` continuously, and a derating forces a wide replan.
- **Stuck gimbal.** Resolver angle against a servo model driven by the commands;
  a residual above 0.4° for 0.15 s latches the axis. The controller holds that
  axis, re-solves the free one and lets the RCS absorb the residual torque.
  Thrust is then capped so the stuck-gimbal disturbance torque stays within 90 %
  of RCS authority, and guidance replans under that cap. If the cap would fall
  below minimum thrust, it is not applied: the vehicle keeps braking authority and
  the RCS does what it can.
- **Sensor health:** GNSS and altimeter stale after 1 s, IMU dropout, and
  navigation degraded when position σ > 5 m.
- **Modes:** `powered_descent` (G-FOLD) → `terminal_descent` at the gate (15 m
  above touchdown CoM height) → `landed` on leg contact, engine off.
- **Terminal descent below the gate** is a feedback law, not G-FOLD:
  - vertical: track `v_ref = −(1 + 0.2 h)` m/s, capped at 6 m/s;
  - horizontal: track a velocity toward the pad, `0.5 e`, saturated at
    `min(1.2, 0.25 + 0.15 h)` m/s so translation slows near the ground;
  - while still more than 1 m off the pad below 6 m, cap the descent rate at
    0.5 m/s so the vehicle translates before it touches down;
  - thrust tilt is limited to 8°.
- **`abort` (latched safe mode):** upright, horizontal velocity nulled, descent
  rate capped at 20 m/s and slowing with height. It is entered on any of:
  - navigation lost (GNSS and altimeter both silent for 8 s, or position σ > 25 m),
  - attitude excursion (tilt > 35° or body rate > 1 rad/s),
  - guidance failure (no plan 2 s after start, or the plan expired more than
    0.5 s ago while still above the gate).

## Simulation harness (`sim-runner`)

The closed loop runs in-process with deterministic stepping: sample sensors,
`tick` the flight computer, then step the plant 10 ms. After touchdown one more
tick lets the flight computer see leg contact. A run with no touchdown by
120 s counts as a failure.

### Dispersions (1σ, clipped at 3σ)

| quantity | dispersion |
|---|---|
| initial position | nominal (200, −150, 1500) m, σ 60 m per axis |
| initial velocity | nominal (−12, 10, −60) m/s, σ 4 m/s per axis |
| attitude / body rate | tilt σ 1.5° (random azimuth) / σ 0.5 °/s per axis |
| propellant / dry mass | σ 15 kg / σ 1 % |
| thrust / Isp / C_D A | σ 1.5 % / σ 1 % / σ 10 % (unknown to the flight software) |
| wind | w10 ~ U(0, 10) m/s, heading ~ U(0, 2π), α ~ U(0.10, 0.20) |
| gyro bias | σ 0.002 rad/s per axis |
| initial navigation error | σ 3 m, 0.3 m/s, 0.5° |

Fault mix, one class per run:

- 60 % none.
- 15 % thrust derating: half are an engine-out (η = 0.75), half η ~ U(0.70, 0.90);
  onset U(1, 15) s.
- 10 % stuck gimbal: random axis, onset U(2, 20) s.
- 15 % sensor dropouts: GNSS for 2–6 s, altimeter for 1–5 s, IMU for 50–300 ms;
  each starts at a random time.

Run `i` draws everything from `derive_seed(seed, i)`. Rayon collects results in
index order, so a campaign is identical for any thread count; a test checks this
bit for bit. Wall-clock and latency figures are the only non-deterministic outputs.

### Soft-landing success criteria (all at touchdown)

| criterion | limit |
|---|---|
| vertical speed | ≤ 2.0 m/s |
| horizontal speed | ≤ 1.0 m/s |
| tilt from vertical | ≤ 5° |
| angular rate | ≤ 5 °/s |
| radial miss of the gear point from pad centre | ≤ 5 m (pad radius) |

### Reported metrics

- **Outcomes:** success rate (overall and per fault class), failed-criterion and
  abort counts.
- **Landing miss** over all touchdowns: CEP50 and CEP95 (median and 95th
  percentile of radial miss), "3σ radial" (the empirical 99.73rd percentile),
  maximum.
- **Dispersion:** 95 % covariance ellipse of successful touchdown points (also
  reported over all touchdowns).
- **Touchdown distributions:** vertical speed, horizontal speed, tilt and rate
  (mean, p95, max), and remaining propellant.
- **Guidance:** solve, cycle and failure counts with IPM iterations per solve.
- **Timing:** flight-computer tick latency (all ticks, solve ticks,
  control-only ticks: mean, p99, max), wall-clock time and runs per second.

## Telemetry schema (JSON lines, `schema_version` 2)

Every line is one object with a `type`. Units are SI: metres, seconds, kilograms,
newtons and radians, except where a key ends in `_deg`.

**`meta`** (first line)

- `schema_version`, `dt`, `seed`, `index`, `fault`, `frame`
- `pad` `[x,y,z]`, `pad_radius`, `gate_height`, `criteria {…}`
- `vehicle {dry_mass, prop_capacity, max_thrust, min_throttle, body_radius, body_length, gimbal_max, gimbal_station, cp_station, tank_bottom_station, tank_length, rcs_max_torque, com_station_full, com_station_dry}`
- `wind {speed_ref, direction, exponent}`
- `injected {derate, stuck_gimbal, dropouts[]}`: the faults the plant applies.
  The flight computer is never told about them.

**`tick`** (every 10 ms)

| field | meaning |
|---|---|
| `t` | simulation time |
| `mode` | `powered_descent` \| `terminal_descent` \| `landed` \| `abort` |
| `abort_reason` | `none` \| `navigation_lost` \| `guidance_failure` \| `attitude_excursion` |
| `truth.pos`, `truth.vel` | true CoM position and velocity (world) |
| `truth.quat` | true attitude `[w,x,y,z]`, body to world |
| `truth.omega` | true body rate |
| `truth.mass`, `truth.prop`, `truth.gear_alt` | total mass, propellant, gear-point altitude |
| `truth.com_station` | rigid CoM station above the gear plane (m) |
| `truth.aero_force`, `truth.aero_torque` | aerodynamic force at the CP and its torque about the CoM (body) |
| `truth.slosh` | `disp[2]`, `vel[2]` (slosh-mass offset from neutral, body x/y), `mass` (kg), `freq_hz`, `force[3]` (on the tank, body) |
| `est.pos`, `est.vel`, `est.quat`, `est.mass` | flight-computer estimates |
| `est.pos_sigma`, `est.heading_sigma`, `est.gyro_bias` | EKF position σ (RMS of axes), heading σ (rad), gyro bias estimate |
| `cmd.throttle`, `cmd.gimbal[2]`, `cmd.rcs[3]` | commands |
| `cmd.thrust_vec` | commanded thrust vector (world, N) |
| `act.thrust`, `act.gimbal[2]`, `act.rcs[3]` | actual actuator outputs |
| `guidance` | `has_plan`, `event` (`idle`/`evaluated`/`adopted`/`failed`), `t_go`, `tf`, `plan_fuel`, `solves`, `solve_failures`, `infeasible_candidates`, `cycles`, `cycle_failures`, `last_iterations` |
| `faults` | bit field (below) |
| `fault_names` | names of the set bits |
| `eta` | estimated thrust efficiency |
| `wind` | wind velocity at the vehicle |

Fault bits: 0 `thrust_derated`, 1 `gimbal_stuck_x`, 2 `gimbal_stuck_y`,
3 `gnss_stale`, 4 `altimeter_stale`, 5 `imu_dropout`, 6 `nav_degraded`,
7 `guidance_fallback`.

**`plan`** (whenever guidance adopts a trajectory): `t`, `t0`, `tf`, `fuel`,
`pos[N+1]`, `vel[N+1]`, `thrust[N]`.

**`summary`** (last line): `landed`, `success`, `failed_criteria`,
`touchdown_time`, `touchdown_pos`, `radial_miss`, `vertical_speed`,
`horizontal_speed`, `tilt_deg`, `rate_deg_s`, `prop_remaining`, `final_mode`,
`abort_reason`, `guidance {…}`.

`results/monte_carlo.json` holds `config`, `criteria`, `fault_mix`, `summary` (all
the metrics above, including `ellipse95 {center, covariance, semi_major,
semi_minor, angle, confidence}`) and `runs[]` (per-run touchdown point, speeds,
tilt, miss, propellant, fault class, final mode, guidance counts). The viewer
reads both files.

## Viewer (`viewer`)

`cargo run --release -p viewer -- results/flight.jsonl --dispersion results/monte_carlo.json`

The binary validates both inputs and reduces the flight to compact columnar
arrays. It inlines those, with the stylesheet and script, into one HTML page,
which it serves at `http://127.0.0.1:8787/` (`--port` to change). Validation
covers schema version 2, record types, monotonic time, quaternion norms and
required fields. The page has no network dependencies: hand-written WebGL2
(plus Canvas 2D for plots), dark theme, one accent colour.

- **Rendering:**
  - devicePixelRatio-aware canvases with 4× MSAA;
  - a procedural ground: an `fwidth`-anti-aliased grid that fades with distance
    into the background, plus a soft contact shadow under the vehicle;
  - the landing pad with concentric range rings (10–250 m) and an overlay label
    layer that rejects overlapping labels;
  - the 95 % covariance ellipse and a dashed CEP95 ring projected on the ground,
    with the Monte Carlo touchdown scatter.
- **Booster:** a lit procedural model built from the body-station geometry:
  - body tube, interstage, grid fins and octaweb skirt;
  - an engine bell rotated by the actual gimbal angles;
  - four landing legs that deploy between 60 m and 25 m;
  - an additive, flickering plume scaled by throttle along the actual thrust
    vector, plus cold-gas puffs from the logged RCS torques.

  It is placed with the logged quaternion and the live CoM station. When the
  camera is far away it is drawn exaggerated in scale, as noted on screen.
- **Trajectories:** screen-space-width ribbons for the true path (flown part in
  the accent colour), the EKF estimate (dashed) and the live G-FOLD plan
  (dashed).
- **Cameras:** Follow, Orbit (auto-rotating), Pad (a ground camera with a
  tracking telephoto field of view) and Overview, with smoothed transitions.
  Drag to orbit, scroll to zoom.
- **Webcast HUD:** mission time and mode, altitude, vertical and horizontal
  speed, a throttle arc gauge, a two-axis gimbal crosshair (actual dot,
  commanded ring), a propellant bar, and badges for slosh amplitude and active
  faults.
- **Side panels:** landing dispersion (scatter, 95 % ellipse, CEP50/95, this
  flight's touchdown), all eight fault flags and a run / Monte Carlo summary.
- **Plots:** altitude, velocity, throttle with `η̂`, gimbal (commanded and
  actual), propellant, slosh amplitude, RCS torque, and a mode / fault-flag
  strip, each min/max-decimated per pixel with a time cursor.
- **Timeline:** play/pause (space), scrub, step (arrow keys) and speed
  (0.25×–10×); the vehicle state is interpolated between ticks for smooth slow
  motion. A URL hash such as `#t=22&cam=pad&play` sets the initial state.
- **Headless use:** `--check` (alias `--smoke`) runs validation and page
  generation, then exits 0. `--export FILE` writes the page. The screenshots
  above are headless Chrome renders of an exported page at device scale factor 2.

## Results

`cargo test --workspace` runs 75 tests: 74 libtest tests plus the harness-less
zero-allocation check, with one ignored timing benchmark. All pass in 38.2 s
wall clock (load average ≈ 42).

They cover:
- **Physics:** free fall, the rocket equation and fourth-order RK4 convergence;
  torque-free momentum and energy conservation; moving CoM and inertia; the live
  gimbal lever arm; CP aero torque sign, magnitude and pitch damping; the
  jet-damping and `İω` terms; slosh decay, period, body coupling and the tank-wall
  bound.
- **Hardware models:** actuators and sensors, including the magnetometer.
- **Flight software:**
  - solver and G-FOLD constraints, including the strict lower thrust bound, drag
    feedforward and bang-bang structure;
  - the EKF, including magnetometer heading observability;
  - TVC tracking and FDIR.
- **System:** closed-loop fault cases, single-run and Monte Carlo determinism,
  the telemetry schema, the no_std wasm32 link check and the viewer.

The zero-allocation test counts 0 heap allocations across 3,353 flight-computer
ticks and 257 SOCP solves.

Measured on an Apple M4 Pro (14 cores) with `--release`. Other workloads were
running on the machine at the same time, which inflates wall-clock and latency
figures. The success and accuracy numbers are deterministic.

`cargo run --release -p sim-runner -- monte-carlo --runs 1000 --seed 42 --out results/`
(2026-12-29, load average 37–57; 999 s CPU over 176 s wall clock, so the 14
worker threads got about 5.7 cores).

| metric | value |
|---|---|
| success rate | **94.6 %** (946 / 1000); every run touched down |
| by fault class | none 611/611 (100 %), sensor dropout 159/159 (100 %), thrust derate 135/137 (98.5 %), stuck gimbal 41/93 (44.1 %) |
| failures | 52 stuck-gimbal runs (31 of them ended in an attitude-excursion abort) and 2 derate runs that touched down at about 5 m/s vertical (an 89 % derate at 5.8 s and a 72 % derate at 14.6 s) |
| landing miss (all touchdowns) | CEP50 0.142 m, CEP95 2.590 m, 3σ (p99.73) 492.8 m, max 716.9 m. CEP95 and beyond are set by the failed runs. |
| 95 % ellipse (successful landings) | semi-axes 0.374 × 0.289 m, major axis at −1.2°, centre (−0.004, 0.000) m |
| touchdown vertical speed | mean 4.910, p95 1.501, max 126.5 m/s |
| touchdown horizontal speed | mean 1.312, p95 1.363, max 69.5 m/s |
| touchdown tilt | mean 3.05°, p95 1.95°, max 171.5° |
| touchdown angular rate | mean 9.16, p95 1.28, max 698.9 °/s |
| propellant remaining | mean 243.9 kg, p5 210.2 kg, min 156.9 kg (of ≈ 500 kg) |
| guidance | 290,483 SOCP solves at 17.3 IPM iterations each |
| non-optimal solves | 12,178: 12,126 infeasibility certificates, 52 numerical, 0 at the iteration cap |
| elastic-infeasible tf candidates | 88,998 |
| replan cycles | 53,281, of which 2,191 failed and kept the previous plan |
| FC tick latency, all ticks | mean 698 µs, p99 15.5 ms, max 168 ms |
| FC tick latency, solve ticks | mean 8.1 ms, p99 73.2 ms, max 168 ms |
| FC tick latency, control-only ticks | mean 2.1 µs, p99 2.4 µs |
| wall clock | 176.28 s, 5.7 runs/s, 33,600 simulated seconds (191× real time) |

Means and maxima of the touchdown distributions include the failed runs; the p95
values reach into them only for horizontal speed, because 5.4 % of runs failed.

**Compared with the previous rigid-body model** (99.0 %, CEP50 0.276 m, 95 %
ellipse 0.75 × 0.57 m): landing accuracy is better (CEP50 0.142 m, ellipse
0.37 × 0.29 m), and the no-fault, dropout and derate classes are at 98.5–100 %.
The overall success rate is lower almost entirely because of stuck gimbals.

The upgraded physics adds a CP aerodynamic moment and slosh, and a dispersed
descent with wind and angle of attack keeps the gimbal deflected more often.
Gimbals stuck at up to ≈ 0.8° were recovered; from ≈ 0.9° up, the stuck torque
during braking exceeds the 1.5 kN·m RCS and those runs are lost. The success
criteria were not changed.

CPU time works out to about 1 s per run, roughly 3.4 ms per SOCP solve. Wall-clock
latency on solve ticks is higher because the cores were shared; the maxima are
preemption by other processes.

## Fault-tolerant supervision & checkpointing (`supervisor`)

On Linux/POSIX hosts, the flight computer can run out-of-process as `fc-node`,
supervised by a separate `fc-supervisor` watchdog process while `sim-runner`
runs the 6-DOF plant and exchanges binary frames over a local Unix datagram
socket.

### Architecture

```mermaid
flowchart LR
    Plant["sim-runner (physics-plant)<br/>100 Hz frame-locked loop<br/>hold-last-cmd on timeout"]
    FC["fc-node (flight-computer)<br/>no_std zero-alloc tick<br/>+ pwrite checkpoint"]
    Sup["fc-supervisor (watchdog)<br/>waitpid(WNOHANG) + 1 ms poll<br/>restart rate limit -> abort"]
    Ckpt[("/dev/shm/ckpt_{0,1}.bin<br/>double-buffered RFCK + CRC-32")]
    HB[("/dev/shm/hb.shm<br/>mmap AtomicU64 heartbeat")]

    Plant -- "SensorPacket (176 B, CRC-32)" --> FC
    FC -- "ActuatorPacket (328 B, CRC-32)" --> Plant
    FC -- "alternating slot pwrite" --> Ckpt
    FC -- "10 ns atomic beat" --> HB
    Sup -- "poll heartbeat_ns & state" --> HB
    Sup -- "SIGKILL / spawn --restore" --> FC
    Ckpt -. "restore highest valid seq" .-> FC
```

- **Process isolation:** three OS processes (`sim-runner` plant, `fc-supervisor`,
  `fc-node`). When no actuator frame arrives within `frame_timeout_ms` (15 ms),
  the plant holds the last actuator command and steps the physics by 10 ms,
  matching real latch-and-hold hardware.
- **Resync:** when a restarted `fc-node` receives a sensor frame ahead of its
  restored tick counter, `FlightComputer::resync_missed_ticks` dead-reckons the
  EKF and propellant mass across the short outage (zero allocations) so plan
  evaluation stays aligned to plant time.

### Link frame format (`RFSP` v1)

All multi-byte fields are little-endian. Every frame starts with
`magic = "RFSP"` (4 B), `version = 1` (u16), `kind` (u8), `pad` (u8),
`seq` (u64), `timestamp_ns` (u64) and ends with an IEEE 802.3 CRC-32 (u32) over
all preceding bytes.

| frame | kind | size | payload |
|---|---|---|---|
| `SensorPacket` | 1 | 176 B | presence/control flags, IMU accel/gyro, altimeter, GNSS pos/vel, magnetometer, gimbal resolvers |
| `ActuatorPacket` | 2 | 328 B | throttle, gimbal, RCS, mode, abort reason, fault bits, restore/fallback flags, `fc_tick`, `restored_seq`, nav & guidance telemetry |
| `ShutdownPacket` | 3 | 28 B | header + CRC-32 for clean teardown |

Corrupt frames fail CRC-32 and are dropped; stale late frames (`seq < expected`)
are discarded.

### Checkpoint format (`RFCK` v1)

`FlightComputer::save_checkpoint` serializes the complete deterministic state
(tick, mode, abort reason, EKF nominal state + 12×12 covariance + held IMU,
mass, engine/FDIR monitors, active/previous/best G-FOLD plans, golden-section
search state, and guidance counters) into a fixed `[u8; 16384]` buffer with
zero heap allocations:

- Header (20 B): `magic = "RFCK"`, `version = 1`, `reserved = 0`, `seq` (u64),
  `payload_len` (u32).
- Payload: fixed little-endian state (~12.4 KB).
- Trailer (4 B): IEEE 802.3 CRC-32 over header + payload.

`CheckpointWriter` alternates between pre-opened `ckpt_0.bin` and `ckpt_1.bin`
in `/dev/shm` using `libc::pwrite`. On restore, `load_latest` validates both
slots and loads the highest valid `seq`; if the newest slot was torn or
corrupted, it falls back to the previous slot (losing at most 1 tick = 10 ms).

### Supervisor state machine

```mermaid
stateDiagram-v2
    [*] --> Starting
    Starting --> Running: spawn fc-node
    Running --> Stopped: exit code 0 (ShutdownPacket)
    Running --> CrashDetected: waitpid non-zero / signal
    Running --> HangDetected: now - heartbeat_ns > deadline
    HangDetected --> Restarting: SIGKILL + waitpid
    CrashDetected --> Restarting: within rate limit
    HangDetected --> EscalatedAbort: restarts > max_restarts in window
    CrashDetected --> EscalatedAbort: restarts > max_restarts in window
    Restarting --> Running: spawn fc-node --restore
    EscalatedAbort --> Running: set force_abort + spawn --restore --force-abort
    Stopped --> [*]
```

Every transition is recorded with monotonic timestamps in `events.json`. On a
production Linux flight computer (e.g. Jetson or Pi), the same mechanism maps
directly to `systemd` `WatchdogSec=` (replacing the mmap beat with
`sd_notify("WATCHDOG=1")`) backed by a hardware timer (`/dev/watchdog`) to
catch kernel hangs as well as userspace freezes.

### Running supervised flights & fault campaign

```sh
# Build all binaries (fc-node, fc-supervisor, sim-runner, viewer)
cargo build --release --bins

# Single supervised flight with mid-descent SIGKILL + viewer replay
./target/release/sim-runner supervised --fault sigkill --fault-time 10.0 --out results/supervised.jsonl
./target/release/viewer results/supervised.jsonl

# Full 10-class fault-injection campaign (50 runs/fault = 500 runs)
./target/release/sim-runner faults --runs 50 --seed 42 --threads 2 --out results/
```

### Measured fault-injection campaign

50 dispersed runs per fault class (500 total, seed 42, randomized fault onset
4–20 s during powered descent, `heartbeat_deadline = 35 ms`,
`frame_timeout = 15 ms`, `max_restarts = 3` per 10 s, 4-core Linux x86_64 VM,
`--release`, wall time 536.1 s):

| fault class | runs | detect p50 / p95 / max (ms) | recovery p50 / p95 / max (ms) | stale ticks p95 | max lost state | landing success | miss p95 (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `baseline` (no fault) | 50 | — | — | 0.0 | 0 | **100.0 %** (50/50) | 0.344 |
| `sigstop_hang` | 50 | 35.5 / 36.0 / 36.0 | 44.1 / 56.9 / 58.2 | 3.0 | 0 | **100.0 %** (50/50) | 0.342 |
| `sigkill_crash` | 50 | 0.8 / 1.4 / 1.6 | 20.0 / 24.9 / 27.0 | 1.0 | 0 | **100.0 %** (50/50) | 0.343 |
| `in_process_panic` | 50 | 1.1 / 1.6 / 1.7 | 19.2 / 24.1 / 27.7 | 1.0 | 0 | **100.0 %** (50/50) | 0.344 |
| `infinite_loop_hang` | 50 | 35.6 / 36.0 / 39.0 | 45.5 / 55.0 / 57.8 | 3.0 | 0 | **96.0 %** (48/50) | 0.401 |
| `dropped_frames` (5-tick burst) | 50 | 15.1 / 15.1 / 15.1 | 75.6 / 82.2 / 84.3 | 5.0 | 0 | **92.0 %** (46/50) | 17.123 |
| `corrupt_frames` (5-tick burst) | 50 | 19.0 / 23.7 / 27.0 | 106.8 / 115.7 / 120.5 | 6.0 | 0 | **94.0 %** (47/50) | 21.870 |
| `delayed_frames` (3× 23 ms) | 50 | 19.5 / 23.8 / 67.3 | 57.5 / 66.8 / 71.1 | 4.0 | 0 | **100.0 %** (50/50) | 0.339 |
| `cpu_starvation` (180 ms, 3 hogs, `--rt-priority 50`) | 50 | — | 184.4 / 186.4 / 187.3 | 0.0 | 0 | **100.0 %** (50/50) | 0.344 |
| `corrupt_checkpoint` | 50 | 0.9 / 1.4 / 4.4 | 19.7 / 24.7 / 31.9 | 11.0 | 1 | **94.0 %** (47/50) | 4.479 |

Key observations and caveats:
- **Zero lost state on crashes/hangs:** `sigstop_hang`, `sigkill_crash`,
  `in_process_panic`, and `infinite_loop_hang` restored with 0 lost ticks across
  all 200 runs; `corrupt_frames` rejected 250 / 250 bit-flipped frames via
  CRC-32 with 0 spurious restarts; `corrupt_checkpoint` triggered 50 / 50 clean
  fallbacks to the previous slot (exactly 1 lost tick).
- **CPU starvation with real-time priority:** the `cpu_starvation` row above was
  measured again on 1 January 2027 at commit `3682aaa` (50 runs, seed 42,
  `--rt-priority 50`) in a 2-core Linux 7.0 arm64 container. All 50 runs landed
  with 0 restarts. `SCHED_FIFO` is optional; without `--rt-priority`, normal
  scheduling is used. The original normal-priority run (4-core Linux x86_64 VM)
  landed 27/50 and is described next.
- **Sustained CPU starvation (normal priority, original run):** pinning `fc-node` to one core at `nice +19`
  under 3 competing spin threads for 180 ms trips the 35 ms watchdog multiple
  times (181 total restarts across 50 runs, including 1 real torn-checkpoint
  fallback), exceeding `max_restarts = 3` and escalating to safe abort on 23
  runs. Real flight software would prevent this with `SCHED_FIFO` priority and
  isolated cores (`isolcpus`).
- **Stale-command attitude sensitivity:** holding a non-zero gimbal deflection
  constant for 5–11 ticks (50–110 ms) during a high-thrust braking turn can push
  tilt past the 35° abort limit, accounting for the few non-landings in
  `dropped_frames`, `corrupt_frames`, `infinite_loop_hang`, and
  `corrupt_checkpoint`.
- **Testbed caveats:** measurements are on a 4-core Linux VM over local Unix
  datagram sockets (not a real RS-422/CAN/SpaceWire bus or `PREEMPT_RT` kernel),
  and healthy ticks run frame-locked as fast as the link responds while outage
  ticks pace at real wall-clock `frame_timeout_ms`.

### CPU starvation with real-time priority

`--rt-priority N` runs `fc-node` as `SCHED_FIFO` at priority N and `fc-supervisor`
one level above it, so a stuck flight computer cannot starve its own watchdog. If
the kernel refuses, both exit with an error and do not carry on at normal priority.

```sh
./target/release/sim-runner faults --runs 50 --seed 42 --fault starvation --out results/
./target/release/sim-runner faults --runs 50 --seed 42 --fault starvation --rt-priority 50 --out results/
```

The fault is unchanged: `fc-node` pinned to core 0 at `nice +19`, 3 spin threads on
the same core for 180 ms, the same 50 scenarios and fault times. Each setting ran
twice on 30 December 2026, in the order normal, FIFO, FIFO, normal:

| `fc-node` scheduling | landed | restarts | stale ticks p50 / max |
|---|---:|---:|---:|
| normal, `nice +19` | 46/50, 45/50 | 50, 57 | 12 / 13 |
| `SCHED_FIFO` 50 | 50/50, 50/50 | 0, 0 | 0 / 0 |
| normal, `nice 0` (one run of 50) | 50/50 | 0 | 1 / 3 |

- These ran in a container with 4 cores of a Linux 7.0 arm64 VM on an Apple M4 Pro.
  The original 27/50 normal-priority result came from a different x86_64 VM, so
  compare only within one table.
- `nice 0` alone also lands every run here, so much of the failure comes from the
  `nice +19` the fault gives the flight computer. It still misses up to 3 ticks per
  flight, where `SCHED_FIFO` misses none.
- `SCHED_FIFO` does not make this a real-time system. The kernel is not
  `PREEMPT_RT`, the VM shares the laptop with other work, and no worst-case latency
  was measured. It also does not help with a real hang: `infinite_loop_hang` landed
  47/50 with and without it.

## Limitations

- Flat, non-rotating Earth; constant gravity.
- Aerodynamics are a linear normal-force slope with a fixed CP: no Mach
  dependence, no stall, and no grid-fin deflection control.
- Slosh is the first lateral mode only, as an equivalent spring-mass with a
  model-based placement of the slosh mass; no rotary or vertical modes. The
  Coriolis force of the CoM's motion inside the body is neglected.
- The flight software knows the moving CoM from nominal geometry but does not
  model slosh, wind or the CP normal force; feedback absorbs them. Drag
  feedforward assumes still air.
- The terminal phase below the 15 m gate is a feedback law, not G-FOLD.
- The richer physics raises typical gimbal deflection: the CP moment is about
  1–3 kN·m early in the descent. A gimbal stuck at more than about 1° during
  high-thrust braking exceeds RCS authority and is not recoverable, which is
  where the stuck-gimbal failures come from.
- Guidance solves run inside the 10 ms tick, one per tick. A solve takes ≈ 3–4 ms
  on one unloaded core, but under heavy machine load single solve ticks can
  exceed the control period. A flight implementation would run guidance in a
  lower-priority task.
- The no_std check links the flight software into a `#![no_std]` wasm32 cdylib
  with its own panic handler. No embedded ARM target was installed to cross-build.
