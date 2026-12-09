# USBL pinger calibration

The calibration record of the pinger filter (`pinger_estimator`, `config/pinger_filter.yaml`), and how
to redo it. The defaults of `pinger_filter.yaml` **are** the values below: change them only when the
hardware or the site changes (section 6). What to touch for the brush robot is in `FIELD_TUNING.md`,
"Pinger filter".

**Calibrated:** 2026-12-04, one harbour day, Control `e504241`, MCS `5ed89ab`; rebuilt from the run bags
on 2026-12-06. The full record (`report.md`, `robot_report.md`, `journal.md`, `report_pack.zip`, every
fit and replay output) is outside the repository, in `~/Desktop/randomData/pinger_field/2026-12-04/`.

## 1. Set-up

- **Pinger:** hung on a quay wall, roughly 1–2 m deep (read 1.7 m), at one fixed spot.
- **Water Linked:** the receivers sit at the boat's centre (lever arm 0), with Water Linked's default
  origin (`uwgps_log` without `--antenna`).
- **The paths ran *beside* the pinger, never around it:** 8–25 m from it and never closer than 5 m to
  the wall. A circle around a pinger on a wall would put the boat on the wall.
- **Expect wall echoes.** The pinger's bearing is wrong on 3–15 % of fixes while their range is right,
  mostly when the pinger is astern and farther than 20 m. Wrong ranges are rarer (≤ 2.4 %); 5 echoes
  read 60–117 m in a 9-min run.
- **Odometry:** `/blueboat/odom` ran at 3 Hz during the calibration runs and at 30 Hz afterwards. The
  latency held at both rates.
- **Station:** a session with pinger mode **Log pinger only**, preset `slow_rov`, and a run bag per run
  (the default).

## 2. Calibrated values

The bootstrap over laps understates the spread by about 25 %; the ± below include that correction.

| Parameter | Value | ± | Method (runs) |
|---|---|---|---|
| `latency_s` | 0.81 s | 0.07 s | `fit_geometry.py` on the circle and the eight together. Alone: 0.83 and 0.77 s. The turn check agrees (0.81 s). The lawnmower at 30 Hz odometry alone: 0.97 ± 0.25 s |
| `mount_yaw_deg` | −11° | 6° | Same fit. Alone: −13 and −5°. The ± is the run-to-run spread. The boat's heading did not drift (course over ground − heading stayed at −2 to −4° all day). With the pinger at one spot outside every path, mount is the weakest value |
| `y_sign` | +1 | – | Same fit: the mirror fits 4.2× worse (3.6× and 5.2× alone) |
| `lever_x_m`, `lever_y_m` | 0, 0 | – | `--fit-lever` gave (0.32, 0.40) m with no better fit |
| `z_sign` | +1 | – | the depth read +1.7 m |
| `range_floor_m` | 1.0 m | measured 0.64 m | `noise.py` on the circle, the eight and a second still run: the error along the line of sight is 0.64 m at every range up to 30 m. 1.0 m allows for correlated fixes |
| `range_k` | 0.04 | measured ≈ 0 | Same. 0.04 keeps 30–80 m fixes from being over-trusted (mean NIS on the two long lawnmowers 24 → 13.5 and 14 → 8, against 0.02) |
| `sigma_bearing_deg` | 28° | measured 12.9° | Same. Fixes are correlated over several seconds (lag-1 0.73), so a filter fed every fix is about 2.5× overconfident. With 13° it reported NIS 7–29 and jumped falsely 3 times; with 28°, NIS 1.9–4.9 and no false jump |
| `sigma_heading_deg` | 4° | – | carries the mount spread between runs |
| `sigma_time_s` | 0.2 s | < 0.22 s | not measurable: the spread does not grow with the yaw rate |
| `use_wl_std` | false | – | Water Linked's `std` is about 3× the real error and does not rank good against bad fixes (Spearman 0.00–0.11) |
| `max_range_m` | 90 m | – | genuine fixes reached 83 m on the lawnmowers. Set it per site |
| `gate_soft`, `gate_hard` | 5.99, 18.42 | – | Unchanged. On the brush-robot data, gate_soft 3 jumped falsely and 9.21 started slower; gate_hard 13.8 and 40 changed only the share of fixes ignored |
| `reinit_radius_m` | 6 m | – | About 2× the sideways error at 10–15 m. 4 m was slow to jump with the pinger 22 m away (7–180 s, against 4–6 s); 2 m was slower on the brush robot |
| `reinit_n` | 6 | – | Brush robot: 5 and 4 jumped falsely, 8 was 1.3 s slower. A robot parameter, see `FIELD_TUNING.md` |

**Pinger position (session frame):** (−24.55, −5.05) m, ± (0.40, 0.08) m, i.e. 33.931657 N,
130.730257 E.

## 3. Parameters with no effect in the field data, and why

| Parameter | Why it had no effect | When it would matter |
|---|---|---|
| `require_position_valid`, `min_receivers` | The raw endpoint never sent `position_valid` or the receiver flags | If the source (`filtered`) or the Water Linked firmware changes |
| `v_max` (0.5 m/s), `v_hard` (1.5 m/s) | The brush robot is slower than both (0.1–0.3 m/s); 0.3 vs 0.5 and 0.5 vs 5 gave the same result | For a faster vehicle, or a pinger carried by hand |
| `init_n`, `init_radius_m`, `init_window_s`, `reinit_window_s` | The estimate started at once and no value tried changed anything | Sparse fixes (a poor acoustic site) |
| `min_range_m` | One fix closer than 0.2 m in 20 min | A pinger right under the boat |
| `depth_drift`, `depth_sigma_m` | They act on the depth only | A display of the pinger's depth |
| `static_drift` | Used only by the `static` model | A pinger on a fixed object (`static_target`) |

## 4. Redoing it: four station runs

Every mission is a non-GPS-anchored mission. At **START RUN** the station moves it rigidly onto the
boat: the first point on the boat, the first heading along the boat's heading. A **GPS-anchored mission
is not moved**, and is flown where it was drawn (on 2026-12-04 two such missions came too close to the
pinger and the wall). Before each run: **Update Mission** (mode Log pinger only), wait for "loaded",
place the boat, **START RUN**. Speed 0.5 m/s. The examples assume the wall runs straight with the
water on one side.

| Run | Mission (designer pattern) | Place the boat at START RUN | Length |
|---|---|---|---|
| 1. Still | Station Keeping, or "(no path)" and a Manual Target set **after** START RUN | 10–15 m from the pinger. Turn the boat on the spot so the pinger is seen ahead, abeam and astern (see 6, the mirror) | 5 min |
| 2. Circle | Circle, radius 8 m, 72 points, CCW, Repeat forever | The circle's centre is R to the boat's **left**, abeam. Put the boat 8 m out from the pinger, heading along the wall with the wall on its right: the circle then spans 8–24 m from the pinger, away from the wall | ≥ 3 laps (8 min) |
| 3. Figure eight | Figure Eight, lobe radius 6 m (the eight is 12 m long, 6 m wide), 72 points, Repeat forever | The eight starts at its crossing, its long axis 45° to the right of the boat's heading. Put the boat 15 m out from the pinger, heading 45° left of the wall's direction: the eight then lies along the wall, 12–19 m from the pinger | **the longest, ≥ 15 min**. Latency comes mostly from here |
| 4. Lawnmower (check) | Lawnmower 24 × 12 m, spacing 4 m | It starts at its start corner, the first leg along the boat's heading, the rows stepping to the **left**. Start 8 m out from the wall, heading along it with the wall on the right and the pinger 12 m ahead: the pattern then spans 8–23 m from the pinger | 4–5 min |

**After runs 1–3**, with `D` the day folder (outputs go there):

```bash
cd tools/pinger_calibration
/usr/bin/python3 fit_geometry.py --day $D <run2 folder> <run3 folder> --latency-step 0.05   # geometry, also each run alone
/usr/bin/python3 noise.py --day $D <run1> <run2> <run3>                                     # noise with that geometry
/usr/bin/python3 replay.py --day $D <run4> --tuning <new set>                               # the check
```

Write the new values into a file (`preset: slow_rov` + `params:` lines; the fit prints them). Then, in
the station: **Update Mission → Pinger filter → Advanced… → Load YAML…** that file → **OK** → **Apply
to next run**, and fly Run 4. Load it again after every edit of the file. When the values are final,
make them the defaults in `config/pinger_filter.yaml` (with their provenance) and rebuild.

### Pass criteria for Run 4

| Criterion | 2026-12-04 result |
|---|---|
| fix clouds of opposite passes coincide | met (0.5 m) |
| mean NIS ≈ 2 | met (1.84) |
| 5–10 % down-weighted | 1.5 %, expected with the inflated noise |
| estimate within its 95 % circle of the fitted pinger | 52 % only: the open offset |
| no false jump | met |

A slow, position-dependent offset of 2–4 m remains, so **the 95 % radius the station shows is optimistic
by about ×1.5–2**.

## 5. The tools (`tools/pinger_calibration/`)

`fit_geometry.py`, `noise.py`, `replay.py`, with `load.py` and `pftools.py`, import this checkout's
`pinger_filter.py` and `pinger_params.py`. They read run folders (bag plus origin sidecar).
`make_tuning_figures.py` redraws the station's Field-tuning pictures from the brush-robot run. See the
folder's README.

## 6. When to redo it

- **Geometry** (`latency_s`, `mount_yaw_deg`, `y_sign`, lever): the antenna moved or remounted; the
  network or telemetry link changed (`latency_s` is the fix's delay minus the odometry's delay);
  Water Linked firmware or settings changed.
- **Noise** (`range_*`, `sigma_*`, `use_wl_std`): Water Linked firmware or settings changed, or a site
  with different acoustics.
- **`max_range_m`:** per site.

## 7. Open problem: the left/right mirror

During the still run of 2026-12-04 Water Linked reported the pinger mirrored left/right for the whole
3-min hold (pinger astern-left at 16–18 m; 73 % of its fixes fit only with `y_sign −1`). The cause is
unknown and it can return whenever the boat holds with the pinger astern, which is why the still run
turns the boat to see the pinger from several sides. Elsewhere mirrored fixes were 0.5–3 %.
