# FIELD TUNING — `master_control.py`

## Shared — all modes

📍 `blueboat_control/src/master_control.py:475` (`control_dt`), `:584–602` (thrust, timeouts)

| Parameter | Default | Used in | Effect |
|---|---|---|---|
| `control_dt` | 0.05 s | `timer_callback` | Control-loop period. The governor rescales with it and the MPC solve must finish inside it. |
| `thrust_limit` | 20.0 N | `publish_thrust` | Uniform per-pair saturation — the ratio between the two thrusters is preserved, never clipped per side. Also feeds the allocator and the MPC input bounds. |
| `min_thrust` | 2.0 N | `solve_LoS` | ESC breakaway floor on the pinger pursuit surge; `0.0` = the unfloored law exactly. Keep-location (§4) needs none. |
| `path_request_timeout` | 1.0 s | `timer_callback` | Re-issue a `/path_request` whose answer never came. Without it one lost response wedges the node for the run. |
| `path_stale_timeout` | 1.0 s | `timer_callback` | Older window → the governor **holds `tau`** instead of running open-loop. |
| `arrow_timeout` | 0.5 s | `timer_callback` | Dead-man of the station's arrow-key stream (20 Hz): an older command is not applied — zero thrust, and arrow control stays engaged rather than handing back to autonomous control. |

### Governor (PID, LoS, MPC path following) — `advance_governor`

📍 `blueboat_control/src/master_control.py:478–485` (defaults) · law `:1098`

`tau_dot = path_speed_scale · fac_along · fac_cross`

> The virtual target the controller chases is not played on a clock: it walks the path only as
> fast as the boat keeps up. **Along-track** = how far ahead of the boat the target is; the target
> runs at full speed under `gov_Lmin`, slides down linearly, and freezes at `gov_Lmax`.
> **Cross-track** = how far the boat is off to the side of the line; `gov_Emax` would freeze the
> target on that too, but a boat that is sideways-off is not helped by taking its forward target
> away, so this half ships disabled (`gov_Emax = 0` → factor is always 1).

| Parameter | Default | Effect |
|---|---|---|
| `path_speed_scale` | 1.0 | Global mission speed multiplier; 0.5 = half the authored speed. |
| `gov_Lmin` | 0.5 m | Along-track gap below which the target runs at full authored speed. |
| `gov_Lmax` | 3.0 m | Along-track gap at which the target **stops**; linear between the two. |
| `gov_Emin` | 0.5 m | Same, cross-track. Inert while `gov_Emax = 0`. |
| `gov_Emax` | **0.0** | `0` disables the cross-track factor. Only safe once the inner gains can close a lateral gap. |

---

## 1. PID path following — law in `PID.PIDLoS.compute`

📍 `blueboat_control/src/master_control.py:489–498` (gains), `:510–511` (`hold_*`) · law `blueboat_control/src/PID/PID.py:99`

> **The `hold_*` pair is only for a reference that has stopped moving** (`station_keeping`, a
> finished mission, waiting for a YAML). Normally PID steers along the path tangent — but a
> parked reference has no meaningful tangent, so a boat drifting sideways off it shows no
> along-track error and gets no thrust. Under `hold_speed` the tangent handed to the law is
> swung round to point **at** the target instead, which turns the boat's distance from the point
> into along-track error the normal gains can act on. `hold_radius` is the "close enough" ring:
> the swing fades out inside it so the boat sits still rather than nudging. Both are inert on a
> real path (every trajectory runs faster than 0.05 m/s).

| Parameter | Default real / sim | Effect |
|---|---|---|
| `outer_gains_x` `[kp,ki,kd]` | `[3.5,0.01,0]` / `[8.0,0.01,0]` | Along-track error → surge speed correction on top of the path feedforward. `ki` winds up: keep it tiny. |
| `outer_gains_psi` | `[3.3,0.01,0]` / `[4.0,0.01,0]` | Heading error → yaw-rate reference. ↑ = snappier turn onto the path, weaving if too high. |
| `inner_gains_u` | `[1.0,0,0]` / `[2.5,0,0]` | Surge-speed error → force (N per m/s). |
| `inner_gains_r` | `[1.5,0,0]` / `[2.5,0,0]` | Yaw-rate error → moment. Too high = thruster chatter. |
| `pid_lookahead` (Δ) | 2.5 m | `psi_d = gamma_p + atan2(−e_y, Δ)` (`e_y` = cross-track error, positive with the boat left of the path; same law as §2). Small = aggressive cut back to the line, large = damped. |
| `hold_speed` | 0.05 m/s | Below this authored speed the tangent is rotated toward the bearing to the point, so the along-track term can see the range. |
| `hold_radius` | 0.5 m | On-station radius; the rotation fades out inside it. |

---

## 2. LoS path following — `los_guidance`

📍 `blueboat_control/src/master_control.py:501–512` · law `:1119`

Surge = authored speed feedforward (no along-track integrator); yaw = P-D on heading error.

> **Speeds vs forces — the chain is `speed command → (los_ku) → Newtons`.** LoS asks for a
> *speed*: normally the path's own authored speed, `los_ku` then turns the shortfall between that
> and the boat's measured surge into thrust (`X = los_ku · (u_cmd − u)`).
> **"Hold surge" is an extra speed command added when the reference has stopped moving** — same
> problem as PID above: a parked path point gives zero authored speed, so the boat would sit at
> zero thrust while the current takes it. Under `hold_speed` the law steers straight at the point
> and asks for `los_hold_kx` m/s per metre it is outside `hold_radius`, capped at `los_hold_umax`
> m/s (1 m off → 1 m/s asked, never more than 0.8). That is why `los_hold_kx` is not comparable
> to `los_ku`: it sets *how fast to come back*, `los_ku` sets *how hard to push* to reach any
> speed. Never reverse — the boat turns round first.

| Parameter | Default real / sim | Effect |
|---|---|---|
| `los_lookahead` (Δ) | 2.5 m | `psi_d = gamma_p + atan2(−e_y, Δ)`; small = harder cut onto the line. |
| `los_ku` | 30.0 (was 20.0 until 2026-10-27) | Surge gain, **N per m/s** of speed error: 0.5 m/s short → 10 N. |
| `los_kpsi` | 4.5 (was 10.0 until 2026-10-27) | Yaw moment per rad of heading error: 0.2 rad → 2 N·m. |
| `los_kd` | 1.0 | Yaw-rate damping. **Raise this first** if `los_kpsi` makes the bow hunt. |
| `los_speed_scale` | 1.0 / **2.0** | Scales the commanded speed, not the target's motion — use `path_speed_scale` to slow a mission. |
| `hold_speed` | 0.05 m/s | Below it the law steers at the reference **point** and adds hold surge. |
| `hold_radius` | 0.5 m | Only range outside it produces hold surge. |
| `los_hold_kx` | 1.0 | Hold surge in **m/s per metre** of gap (a velocity, fed through `los_ku`). |
| `los_hold_umax` | 0.8 | Cap on that hold speed (m/s). |

---

## 3. MPC path following — built in `Controller._build_controller`, solved in `ur_mpc.MPCController.solve`

📍 `blueboat_control/src/master_control.py:563–581` (parameters), `:546–559` (`mpc_model`) · solve `blueboat_control/src/MPC/ur_mpc.py:373`

| Parameter | Default real / sim | Effect |
|---|---|---|
| `mpc_horizon` N | 15 / **30** | Prediction steps; sets step `dt = mpc_time/N` and QP size `nv = 2N`. |
| `mpc_time` | 2.5 s / **6.0 s** | Prediction span. ⚠ Real-robot runs stay at 2.5 s — the solve time has never been measured in one. |
| `mpc_Q_diag` `[x,y,psi,u,v,r]` | `[50,50,30,1,1,1]` | Tracking weights: `x/y` for position, `psi` for heading. |
| `mpc_R_diag` | `[0.015,0.015]` / `[0.10,0.10]` | Effort penalty in N². Sets where full throttle becomes cheaper than the error: **0.015 → 0.49 m, 0.10 → 1.26 m, 0.25 → 2.00 m**. Raise it if the MPC saturates. |
| `mpc_qp_iter_max` | 0 = derive | qpOASES working-set budget, `0` → `max(50, 4·nu·N)` = 240 at N=30. ⚠ Never pin it below `nv = 2N`, or a saturating solve fails by construction. |
| `mpc_model` (**not a ROS parameter**) | split in `_declare_tuning_parameters` | Plant: mass, `iz`, added mass `a_*`, damping `d_*` (secant fits at 0.45 m/s / 0.15 rad/s). Edit the file; the first launch afterwards regenerates and recompiles the solver once. |

`/rosout` lines to watch: `MPC solve FAILED …` (commands **zero thrust**, the boat drifts),
`MPC solve took X ms of the 50 ms tick`, and `generated and compiled` vs `reused` at startup.
Not used by this branch: `outer_*`, `inner_*`, `los_*`, `hold_*`, `point_*`, `loiter_*`,
`min_thrust`.

---

## 4. Keep-location — ArduPilot Rover LOITER, `loiter.py` (2026-12-06)

📍 `blueboat_control/src/master_control.py:523` (parameters) · `_hold_at` `:867` · law
`blueboat_control/src/_custom_libraries/loiter.py`

Every held point, in **any** `controller_type`: a manual target (`/blueboat/manual_target ≠
[0,0]`), the station's "hold where released" after the arrow keys, the replanner's
awaiting-hold, the pinger hold, and a path reference that stands still (the end of a non-loop
path until STOP RUN, `station_keeping`, a dwell). Its drive also brings the boat to a moving
path reference further than `path_approach_distance` away before the path controller takes
over (τ frozen meanwhile; MPC used to run straight at ±20 N from far away). A new distant point is first **driven to** (Rover GUIDED:
forward, pivot in place when it is more than `loiter_pivot_angle` off the bow), then **held**
(Rover LOITER): inside `loiter_radius` the boat brakes to a stop and **holds its heading**;
pushed outside it drives back at `(d − R)·loiter_speed_gain`, reversing if the point is behind.
The two loops (speed on the measured surge, yaw rate on the measured rate) write commanded
Newtons through the uniform saturation. It replaced `manual_keep_location` (whose
`manual_hold_*` / `manual_reacquire_radius` / `manual_brake_time` parameters are gone); why
that law spun the boat on the point and drove it off: `.claude/src-thrust-detail.md`
"Keep-location". One column for the boat and both simulations.

| Parameter | Default | ArduPilot | Effect |
|---|---|---|---|
| `loiter_radius` | 2.0 m | LOIT_RADIUS | Hold circle. Inside: drift allowed, heading held, stop. ↓ holds tighter; under ~1.5 m it sits inside GPS noise and the boat starts chasing it again (more yaw, spins come back). |
| `loiter_speed_gain` | 0.5 1/s | LOIT_SPEED_GAIN | Return speed per metre outside R (and the final approach of a drive). |
| `loiter_speed_max` | 1.0 m/s | WP_SPEED | Cap of every desired speed (drive and return). |
| `loiter_type` | 0 | LOIT_TYPE | 0: point behind → reverse to it (heading kept); 1: always turn bow-first. |
| `loiter_reverse_hysteresis` | 0.35 rad | — | The reverse decision switches at 90° ± this (no chatter at the beam). |
| `loiter_arrive_radius` | 1.0 m | WP_RADIUS role | A drive ends (the hold starts) here, or when the point is passed. |
| `loiter_pivot_angle` / `_exit_angle` | 1.05 / 0.35 rad | WP_PIVOT_ANGLE | Drive: turn in place beyond 60°, until within 20°. |
| `loiter_accel_max` / `loiter_decel_max` | 0.5 / 0.5 m/s² | ATC_ACCEL_MAX / ATC_DECEL_MAX | Slew of the desired speed: how hard it speeds up and **brakes**. |
| `loiter_stop_speed` | 0.1 m/s | ATC_STOP_SPEED | Below it, with a zero demand, zero surge (no hunting in the deadband). |
| `loiter_speed_ff` | 20 N/(m/s)² | (cruise throttle) | Steady commanded surge `ff·u|u|` (identified plant). Field 2026-12-04: 40 N → 1.2 m/s, i.e. ~28; raise if the boat runs slow. |
| `loiter_speed_kp` / `_ki` / `_imax` | 20 N/(m/s) / 5 / 10 N | ATC_SPEED_P/I | Speed loop. |
| `loiter_ang_p` | 0.8 1/s | ATC_STR_ANG_P | Turn-rate demand per rad of heading error (ArduPilot's 2.0 is for a 50 Hz gyro; ours is 4 Hz odometry). |
| `loiter_rate_max` / `loiter_rate_accel_max` | 0.6 rad/s / 1.5 rad/s² | ATC_STR_RAT_MAX / ATC_STR_ACC_MAX | Turn-rate limits. |
| `loiter_rate_ff` | 11 N·m/(rad/s) | ATC_STR_RAT_FF | Steady commanded yaw moment per rad/s (identified 12.9; field ±5 N per side → 16 °/s gives 10.5). |
| `loiter_rate_kp` / `_ki` / `_imax` | 10 / 4 / 4 N·m | ATC_STR_RAT_P/I | Rate loop. |
| `path_approach_distance` | 5.0 m | — | Further than this from a moving path reference (a run started away from the path, "Continue Original Mission" far from where it paused): drive to it first, then path following. |

**Gazebo, `sim_config:=field_equivalent`, calm, 2026-12-06** (`test/gazebo_hold.py`: a manual
target 15 m behind-left, then holding; old = the law before, new = this one):

| | old (PID / LoS / MPC) | new (PID / LoS / MPC) |
|---|---|---|
| drive: arrival within 1.5 m, peak speed (1 s), furthest from the point | 19.5–19.8 s, 1.28 m/s, 15.35 m (drove away first) | 19.5–19.8 s, 1.20 m/s, 15.00 m (pivoted first) |
| hold: distance mean / max | 0.30 / 0.64 m | 0.87 / 1.35, 1.21 / 1.81, 0.38 / 0.54 m |
| hold: yaw-rate rms, saturated, full-power spins | 0.6 °/s, 0 %, 0 % | 0.0 °/s, 0 %, 0 % |

Gazebo's odometry has no position noise, so the old law's failure (steering at a point it sits on,
`.claude/src-thrust-detail.md` "Keep-location") does not show here; that needs the noise and delay
of `test/test_loiter.py` or the water. In calm water the new law stops inside the circle and
creeps (no thrust once below `loiter_stop_speed`) until it reaches R, as ArduPilot's LOITER does.

Offline check of a change before the water: `/usr/bin/python3 test/test_loiter.py --report`
(identified plant ± its 95 % ends, deadband, 4 Hz odometry, noise, wind). In Gazebo:
`python3 test/gazebo_hold.py`.

**Field acceptance card** (score each from the launch log's per-tick `Target:` / `Thrust:` trace
— the only record of a hold outside a run — with the metrics of the 2026-12-04 diagnosis:
distance, share of full-power spins, share of both thrusters under 2 N):
1. Arrow keys, release: holds ≥ 5 min, no spin, within `loiter_radius` + ~1 m in wind.
2. Manual target 10 m **behind**: pivots, drives, stops near the point, no overshoot > R.
3. E-STOP during a drive: thrust zero at once (N4 gate; unchanged).
4. A run (MPC, then PID / LoS) started > 5 m from the path's start: pivots, drives to it, then
   follows; no long straight run at ±20 N.
5. The end of a non-loop path: held until STOP RUN, no spin.
Log lines to expect: `Keep-location: driving to the point …`, `pivoting …`, `arrived … - holding,
heading … deg`, `pushed … off - returning`, `Path reference … m away … driving to it`, `Path
reference reached: … path following resumes`.

> **2026-10-27 retune (path following):** real-boat PID `outer_gains_x` kp 3.0 → 3.5,
> `outer_gains_psi` kp 3.0 → 3.3; LoS `los_ku` 20 → 30, `los_kpsi` 10 → 4.5 (not split, so
> simulation too; the same day's `manual_reacquire_radius` 2.0 → 1.5 m went with the old hold
> law). Simulation PID since: `outer_gains_x` kp 6.0 → 8.0, `inner_gains_u` kp 2.0 → 2.5.
> **No MPC parameter was touched.**

**Pinger branch** (`use_pinger:=True`, `LoS`): the pursuit law `solve_LoS` (a stale estimate
holds through §4's keep-location):

📍 `blueboat_control/src/master_control.py:518` · law `:1192`

| Parameter | Default real / sim | Effect |
|---|---|---|
| `point_k_v` | 0.15 / 2.0 | Surge in `v = 5·ln(k_v·d + 1)`. |
| `point_k_psi` | 100.0 / 60.0 | Yaw rate per rad of bearing; differential `±0.295·yaw_rate`. |
| `min_thrust` | 2.0 N | Breakaway floor, faded over `hold_radius`, killed by `cos(bearing)`. |
| `safety_distance` | **−1.0** / 1.0 | Arrival range: reverse 1 s then **zero thrust for the rest of the run**. Negative disables it, which is the real-boat default. |

With `PID` + pinger, the §1 gains apply in a zeroed body frame.

## Symptom → Things to try

| Symptom | Mode | Try, in order |
|---|---|---|
| Lags the virtual target | PID | `outer_gains_x[0]` ↑, `inner_gains_u[0]` ↑ |
| Lags **and** thrust saturates | any | `path_speed_scale` ↓ |
| Steady offset parallel to the path | PID / LoS | lookahead ↓, then `outer_gains_psi[0]` / `los_kpsi` ↑ |
| Weaving about the line | PID / LoS | lookahead ↑, then `los_kd` ↑ / `inner_gains_r[0]` ↓ |
| Cuts corners | any | `gov_Lmax` ↓, `los_speed_scale` ↓ |
| Target runs away | any | `gov_Lmax` ↓, `path_speed_scale` ↓ |
| Thruster chatter | PID / LoS | `inner_gains_r[0]` ↓ / `los_kd` ↑ |
| MPC pinned on ±20 N | MPC | `mpc_R_diag` ↑ (0.015 → 0.05 → 0.10), check `mpc_model` |
| MPC solve FAILED in `/rosout` | MPC | `mpc_qp_iter_max` = 0, `mpc_horizon` ↓, `mpc_R_diag` ↑ |
| MPC solve-time warnings | MPC | `mpc_horizon` ↓ with `mpc_time` (keep `mpc_time/N` ≈ 0.2 s) |
| Commanded forward, does not move | pinger | check `min_thrust` = 2.0 — the 0–2 N band is inside the ESC deadband |
| Yaw oscillates while holding | keep-location | `loiter_ang_p` ↓, `loiter_rate_kp` ↓ |
| Turns too slowly / never settles its heading | keep-location | `loiter_rate_ff` ↑, `loiter_rate_ki` ↑ |
| Sits at the circle edge in wind | keep-location | `loiter_radius` ↓ (not below ~1.5 m), `loiter_speed_ki` ↑ |
| Drives to a target too slowly / too fast | keep-location | `loiter_speed_max`; slow at a steady speed: `loiter_speed_ff` ↑ |
| Overshoots a target or brakes late | keep-location | `loiter_decel_max` ↓ (earlier, gentler stop), `loiter_speed_kp` ↑ |
| Runs straight / circles when started far from the path | any | `path_approach_distance` ↓ (the drive to the reference takes over sooner) |
| Stops dead at the pinger | pinger | `safety_distance` = −1.0 |
| Cannot hold on `station_keeping` | PID / LoS | `hold_speed` above the authored speed, then `los_hold_kx`/`umax` or `outer_gains_x` |

## Pinger filter

`pinger_estimator` turns the Water Linked fixes into the pinger's world position: each fix is placed
with the boat's pose at the moment it was measured, wild fixes are believed less or ignored, and the
estimate holds still between fixes. Its geometry, delay, accepted fixes and noise are **calibrated**
([docs/PINGER_CALIBRATION.md](docs/PINGER_CALIBRATION.md), 2026-12-04): do not change those values
unless the hardware changed.

### For the brush robot

Use the preset **`slow_rov`**, i.e. the defaults of `config/pinger_filter.yaml`. On the brush-robot
run of 2026-12-04 (20 min, robot 4–12 m from a slow boat), this set gave:

| | Result | How it was measured |
|---|---|---|
| Jitter when the robot stands still | 0.8 m | spread of the estimate while the robot was still (real run) |
| Lag while it moves | 2.9 s, about 0.6 m at 0.2 m/s | motion injected into the real fixes (the robot logged no position) |
| Robot picked up and moved 15 m | caught in 4.4 s (4.9 s at most), no false jump in 20 min | replay with the move injected |
| Mean NIS, fixes down-weighted / set aside | 2.3, 1.8 % / 2.1 % | live, the run's bag |
| Stale | only during a 46 s loss of the boat's odometry (telemetry), back on the first fix | live |

The crew changed nothing by hand during the robot run: this set was in force for all of it.

### If something looks wrong

Only these settings depend on the robot. Change one step at a time, in the station (below).

| Symptom | Setting | Change | What it did on the brush-robot data |
|---|---|---|---|
| The pinger visibly trails the moving robot | `sigma_a` | 0.02 → 0.05 | lag 2.9 → 1.4 s, jitter 0.8 → 1.05 m. At 0.2 m/s the total error rises (1.10 → 1.21 m RMS), so only if the lag is what matters |
| The pinger wanders while the robot stands still | `sigma_a` | 0.02 → 0.01 | jitter 0.8 → 0.65 m, lag 2.9 → 5.5 s |
| The pinger jumps to a wrong place and comes back (echoes off a wall) | `reinit_n` | 6 → 8 | a real 15 m move then takes 5.7 s instead of 4.4 s; no false jump with 6 either |
| The robot was moved and the pinger is slow to follow | `reinit_n` | keep 6 | lowering gains little and brings false jumps: 5 caught a move in 3.9 s, 4 in 2.9 s, but each jumped falsely once in 20 min, and 3 five times |
| The pinger is on a fixed object, not the robot | preset | `static_target` | for the moving robot `static` lagged 18.5 s and jumped falsely 6 times: never for the robot |

If the status goes **stale while fixes keep arriving**, the boat's odometry stopped (telemetry link),
which no filter setting changes.

### How to apply

- **In the station:** **Update Mission → Pinger filter →** a preset, or **Advanced…** → the **Field
  tuning** tab (the two settings above), or **Load YAML…** a saved set → **OK → Apply to next run**.
- **Every Update Mission sends the whole set shown in the station's dialog.** It replaces the set of
  the tuning file (`~/.config/blueboat_control/pinger_tuning.yaml`).
- **Saving or touching the tuning file reloads it.** Between Update Mission and START RUN that blocks
  START RUN ("pinger filter configuration not applied yet") until the next Update Mission.
- **Never choose a custom filter in the Launch dialog.** The estimator then watches the station's
  `last_launch.yaml` instead of the tuning file. Launch with the preset; customise in Update Mission.
- **After rebuilding Control with new defaults, restart the station.** It keeps the session's last
  set in memory and would send the old values as `custom`.

### Not in the tuning file

| What | Where | What it is | When to change |
|---|---|---|---|
| `pinger_source` | `BlueBoat_launch.py` argument (`filter`), or the station's Pinger source | What Follow mode steers to: the filter, or the old v1.1 pinger | Fallback only, if the filter misbehaves in the field |
| `pinger_preset` | `BlueBoat_launch.py` argument (`slow_rov`) | The preset when the tuning file names none | Prefer the station's preset |
| `pinger_filter_yaml` | `BlueBoat_launch.py` argument | Path of the tuning file (`''`: no live tuning) | To keep several tuning files (one per robot or site) |
| `pinger_stale_timeout` | `master_control` parameter (3.0 s) | Follow mode also holds when no estimate *message* has arrived for this long | Only if the network drops messages between the nodes; it is not about USBL fixes |
