# blueboat_control/src — thrust path detail (§5) and bag-replay evidence

*Moved verbatim from `CLAUDE.md` on 2026-11-18 (session 11), which keeps a short summary and points here. Lines marked "(2026-11-18)" were corrected after the move.*

## §5 Thrust path — detail

- `/thruster_input` carries **`[right, left]`**. The convention is consistent across every
  code path: the allocation matrix `B = [[1,1],[0,0],[r,-r]]` with `radius = 0.59/2` puts a
  positive (CCW) yaw moment on column 0; the URDF places `thruster1` at `y = -0.295`
  (starboard) and `thruster2` at `y = +0.295` (port), and the yaw moment of a body-x force at
  `y` is `-y*Fx`, reproducing `+0.295 / -0.295` exactly; `ROV.read_model` sorts thruster
  joints alphabetically, so `forces[0]` drives `thruster1`; `simulation_interface` unpacks
  `r, l = thr_input`; `solve_LoS` builds `[v + 0.295*yaw_rate, v - 0.295*yaw_rate]` (pinger
  pursuit); `loiter.py` splits its wrench `f = X/2 ± N/(2·0.295)` (keep-location);
  `manualMove` treats `input[0]` as right; and the CLI's `move <left> <right> <s>` is stored
  as `[right, left]`.
- **Saturation is uniform everywhere, and it is one number.** PWM clamps to
  `[1100, 1900]`; thrust is bounded by a single rule at every point it can leave a node: `ThrustAllocator.allocate`, `master_control.publish_thrust`,
  `robot_interface.manualMove` and `simulation_interface` all scale the pair by **one factor**
  rather than clipping each side, and all four read a `thrust_limit` parameter defaulting to
  20.0 N. `thrust_limits.scale_to_limit` is the shared implementation.

  **Why uniform, not per-side.** The two thrusters do not carry independent signals — they
  carry one wrench, split into a common mode and a differential (`f = X/2 ± N/0.59`). Clipping
  each side on its own does not clamp that command, it *rewrites* it:

  | | right, left | surge X | yaw N |
  |---|---|---|---|
  | commanded | `[+45, +18]` | 63.0 N | 27.0 N |
  | old per-side clip | `[+20, +18]` | 38.0 N | **2.0 N** |
  | uniform scale | `[+20, +8]` | 28.0 N | 12.0 N |

  The old clip collapsed the differential from 27 N to 2 N, so the harder the controller asked
  for a turn the straighter the boat went — it diverged from the path instead of converging.
  Uniform scaling keeps the right:left ratio, so the direction of the wrench survives and the
  boat holds its commanded turn-per-metre and simply travels it more slowly.

  `publish_thrust` returns the saturated vector, so `/monitoring_data[7:9]`, the `.npy`
  `u1/u2` and the CSV's thrust columns agree with the wire. Thrust recorded above ±20 N in
  older logs comes from `solve_LoS`, which goes through no allocator (30–40 N, then
  per-side clipped), and from simulation, which applied no limit at all.
- **The 0–2 N band does not turn the propellers, and one law lives in it.** The bollard-pull
  table maps 0 N → PWM 1500, 1 N → 1514, 2 N → 1525, so the whole 0–2 N command range lands
  inside a T200 ESC's ~±25 µs neutral deadband. The table itself has no deadband — it crosses
  zero smoothly — so nothing in software knew. Per-law radius at which per-thruster force
  falls under 2 N:

  | law | channel | radius |
  |---|---|---|
  | `solve_LoS`, pinger, **real boat** (`k_v = 0.15`) | surge | **3.28 m** |
  | `solve_LoS`, pinger, simulation (`k_v = 2.0`) | surge | 0.25 m |
  | keep-location (`loiter.py`) | surge, yaw | none: speed and rate loops with integrators |
  | PID point-following | along-track | 1.33 m |
  | LoS station-keeping hold | surge | 0.70 m |
  | PID path-following | cross-track | 0.67 m |
  | LoS path-following | cross-track | 0.30 m |

  Only the first exceeds 2 m, so only it is floored. `solve_LoS` raises its **surge** term to
  `min_thrust * g * max(0, cos(bearing))`, where `g` ramps 0→1 over `hold_radius`. Both
  factors only ever *reduce* the floor, and both reuse a blend this file already applies
  elsewhere — `g` is the PID/LoS station-keeping fade, `max(0, cos)` is `los_guidance`'s own
  feedforward shaping. They are not decoration:

  * **`max(0, cos(bearing))`** — forward surge closes the range by `cos(bearing)` only. An
    ungated floor pushed the boat *away* from a target abeam or behind it while it turned
    round; the unfloored law does not, because its surge is ~0 there. The turn needs no help
    at those bearings — the differential is already 4.6 N per side at 90°, well clear of the
    deadband. Gating cut the modified region from every bearing to **|bearing| ≤ 69.5°**.
  * **`g`** — without it the commanded surge stepped by 1.64 N as the boat crossed 0.5 m
    inbound. With it the command is continuous in `d` (verified: the largest sample-to-sample
    jump scales linearly with sample spacing, slope `min_thrust/hold_radius` = 4 N/m).

  **What is provably not touched.** The `± 0.295*yaw_rate` differential — and therefore the
  yaw moment, which way the boat turns and how hard — is bit-identical across 865 200
  (range, bearing) grid points, and the floor never *lowers* the surge at any of them. The
  modified region is **0.61–3.27 m at |bearing| ≤ 69.5°, 5.7 % of the `d ≤ 12 m` plane**;
  everywhere else the output is bit-identical, and `min_thrust = 0.0` reproduces the original
  law exactly. Since 2026-12-06 `solve_LoS` serves only the pinger pursuit; keep-location
  (`loiter.py`, entry below) needs no floor.

  **What it does change, stated plainly.** Inside that region the floor raises `X` while
  holding `N`, so the commanded surge/yaw ratio rises and the turn radius grows — at
  `d = 1 m`, `X/N` goes 2.68 → 7.66. That is a real change to the commanded wrench. It is
  defensible only because the unfloored command in that region *produces no motion at all*:
  a closed-loop check against an explicit 2 N-per-side deadband has the boat starting 0.8–3.2 m
  dead ahead of a pinger and **never moving**, and starting at 5–8 m it closes to 3.07 m and
  stalls there — the predicted boundary. With the floor it converges from every start, with no
  hunting (tail swing < 0.01 m).

  It settles at **~0.81 m**, not at `hold_radius`: the fade-in itself dips back under the 2 N
  breakaway around 0.8 m, so the boat parks there. That is the price of continuity over a hard
  step, and it is well inside the 2 m bar this work was measured against.
- **Keep-location (2026-12-06): ArduPilot Rover's LOITER, ported (`loiter.py`).** Every held
  point (manual target, the station's hold after the arrow keys, the replanner awaiting-hold,
  the pinger hold, a path reference that stands still such as a path's end) goes through
  `_hold_at` → `loiter.Loiter`; its drive also brings the boat to a far path reference
  (`.claude/src-control-detail.md` "Far from the reference"). It **replaced**
  `manual_keep_location` and the manual branch of `solve_LoS` on owner order, with no legacy
  switch. Their parameters `manual_hold_radius`, `manual_reacquire_radius`, `manual_hold_kx`,
  `manual_hold_umax` and `manual_brake_time` are gone.

  **Why the old law failed in the field.** The evidence is the 2026-12-04 session
  (`~/.ros/log/2026-12-04-12-23-10-186619-kyyrron-32493/launch.log`: master_control's per-tick
  Target/Thrust print is a 20 Hz trace, 29 min within 1.5 m of a target) and the run bag
  `Robot_data/2026_12_04-13_33_17-poslog/` (`rc/override` equals `rc/out`, so the commands
  reach the motors exactly).
  1. *It steered at the point it sat on.* The yaw term `0.295·point_k_psi·bearing` (k_psi 100,
     so 14.75 N/rad per side in the hold) has no yaw-rate feedback (ζ ≈ 0.35 on the identified
     plant before the odometry delay). Within 0.5 m the bearing is position noise and flips
     through ±180°: there the command was a **saturating ±20 N spin on 22 % of ticks**. The same
     22 % comes out of `test/test_loiter.py`'s plant with 0.3 m noise and the old law.
  2. *A full-power spin is not in place.* At 14:42:52, on station at 0.1 m, the spin carried the
     boat off at 0.6–0.9 m/s to 9.4 m in 11 s. Past 1.5 m the pursuit law took over. Its surge
     was **not gated by bearing** (forward with the target behind) and, through the double log,
     was 7 N per side at 1.5 m and 16 N at 8.7 m, with no speed feedback or acceleration limit.
     That was the "accelerates hard and is hard to stop".
  3. *Dead zones and a fake brake.* Inside 1 m the surge was 0, and a yaw error under 7.8° gave
     under 2 N, which is in the ESC deadband. Between 0.5 and 1.0 m **both thrusters were under
     2 N on 39 % of ticks**, and from 1.0 to 1.5 m the surge was at most 4 N. The arrival "brake"
     `[-1, -1]` (PWM 1471/1529) also sat in the deadband. That was the "does nothing and drifts
     away".

  **What replaced it** (the full law, its ArduPilot sources and knobs are in `loiter.py`):
  - A distant point is driven to as Rover GUIDED does: forward only, speed
    `min(speed_max, speed_gain·d, √(2·decel·d))`, and a skid-steer pivot beyond
    `loiter_pivot_angle`.
  - Then it is held as Rover LOITER does. Outside `loiter_radius` the speed is `(d − R)·speed_gain`
    toward the point, reversing if the point is behind (`loiter_type` 0, with hysteresis).
    **Inside R the heading is held**, never steered at the point.
  - Both channels are cascades on measured feedback: the surge from the odometry twist (N3) and
    the yaw rate, each with feed-forward + PI, anti-windup and acceleration-limited demands. The
    speed loop brakes with real reverse thrust. Below `loiter_stop_speed` with a zero demand the
    surge output is 0 (Rover's "stopped").
  - The wrench is uniformly scaled to `thrust_limit`, as everywhere.

  **Measured** (`test/test_loiter.py`, identified plant, 2 N deadband, 4 Hz odometry 0.3 s late,
  0.3 m position noise; 5 seeds, wind along x unless stated):

  | case | old law | Rover-LOITER port |
  |---|---|---|
  | on station, calm: full-power spin / yaw-rate rms | 21.7 % / 21.9 °/s | 0 % / 0.1 °/s |
  | wind 5 N: distance mean / p95 / yaw-rate rms | 1.38 / 2.31 m / 8.5 °/s | 2.29 / 2.89 m / 4.0 °/s |
  | wind 10 N: distance mean / p95 / yaw-rate rms | 2.75 / 3.25 m / 5.5 °/s | 2.72 / 3.22 m / 3.7 °/s |
  | arriving at 1 m/s on the point: furthest | 2.22 m | 1.60 m |

  In steady wind LOITER settles **at** its circle, as ArduPilot's does: the boat drifts inside R
  and drives back from the edge. A smaller `loiter_radius` holds tighter, but below about 1.5 m
  it sits inside the position noise and the boat chases it again. With R = 1.0 the yaw-rate rms
  in wind is 13–15 °/s and spins come back. Gazebo results (`sim_config:=field_equivalent`,
  `test/gazebo_hold.py`) are in `FIELD_TUNING.md` §4.

  *History.* Until 2026-09-03 `solve_LoS` latched to zero thrust on arrival, and a current
  carried the boat away. The 2026-09-03 `manual_keep_location` held with a proportional surge
  and the pursuit law's yaw term, which is the law the 2026-12-04 field day showed to be
  unstable.

## Bag replay — evidence (2026-10-27)

Run `2026_10_27-16_10_14-HarbourMPC`: roll std 6°, ±20° at 0.6–2 Hz, recorded at **4.2 Hz**.
The autopilot's ATTITUDE (#30) from `/uas1/mavlink_source`, timed by `time_boot_ms` (the
lower envelope of receive − boot removes WiFi delays up to 119 ms), matches
`/mavros/imu/data` to < 0.1°. On that bag's 25 Hz bursts decimated to 4 Hz, the Hermite
interpolation is 0.60° RMS / 1.5° max against slerp's 1.30 / 3.2. The heave gate pins the
waterline there (EKF z std 1.73 m, 37 % clipped: altitude noise). End to end
(`flat_5p0m`, `placement:=origin`): all 1201 pings used `pose_100hz` (age ≤ 20 ms), replayed
roll correlates with the bag's ATTITUDE at 0.9987 (0.9993 at `rate:=2`), and the two
transducer heights are antiphase, = 0.285·sin(roll), corr 1.000. Synthetic 60 s bag: pose
error 1 mm, attitude 0.01°, 0.8 mm drift over 2 s paused under `very_strong` current +
`rough` waves.
