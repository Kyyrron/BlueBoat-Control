# Pinger calibration tools

The offline tools of the USBL pinger calibration (`docs/PINGER_CALIBRATION.md`). They import THIS
checkout's `blueboat_control/src/_custom_libraries/pinger_filter.py` and `pinger_params.py` (set
`PINGER_LIB` to use another folder), so they map and filter fixes exactly as `pinger_estimator` does.
Every output records the commit and the library's file hashes.

They run with `/usr/bin/python3` (numpy, scipy, matplotlib, PyYAML) and read a run folder
`~/ros2_ws/data/Robot_data/<date>-<note>-poslog/`: its bag (MCAP, read directly, no ROS needed) and its
`-origin.yaml` (session frame, and the filter set in force at the run's start). `--day <folder>` is
where outputs go.

| Tool | Does | Output |
|---|---|---|
| `load.py --day D RUN…` | Summary per run: fix rate, invalid fixes, odometry rate, ranges, set at start | `D/runs/<run>.summary.json` |
| `fit_geometry.py --day D RUN… [--latency-step 0.05] [--fit-lever] [--out F]` | Fits `latency_s`, `mount_yaw_deg`, `y_sign` (lever optional) and the still pinger's position from runs beside a still pinger. Lap bootstrap (a lower bound: about 25 % too narrow), turn check | `pinger_fit.json`, `.png` |
| `noise.py --day D RUN… --fit F [--trim-start S] [--out F]` | Noise with the geometry fixed: σ along / across the line of sight per range bin, against the yaw rate, lag-1 correlation, Water Linked `std`, wild-fix share. Suggests `range_floor_m`, `range_k`, `sigma_bearing_deg`, `sigma_time_s` | `noise.json`, `.png` |
| `replay.py --day D RUN… [--mode normal\|brush\|jump\|dropout] [--tuning FILE] [--set k=v] [--fit F] [--no-fit-geometry]` | Runs the filter offline on the recorded fixes (`normal`: score against the fitted still pinger) or on fixes with injected motion (`brush`, a 15 m `jump`) or a `dropout` | `replay_<mode>_<label>.json` |
| `make_tuning_figures.py [--run RUN]` | Redraws the station's Field-tuning pictures (`config/pinger_tuning/*.png`) from the brush-robot run of 2026-12-04 | the PNGs |

Parameter order in `replay.py`: defaults ← preset ← tuning file ← the fit's geometry (unless
`--no-fit-geometry`) ← `--set`. With `--no-fit-geometry` and no tuning file it replays the defaults
of `config/pinger_filter.yaml`.

Injected motion (`brush`, `jump`, `make_tuning_figures.py`) adds a known displacement to the REAL fixes
and rebuilds the acoustic value each fix would have had. Water Linked repeats one fix over 2–3 polls,
so each fix is rebuilt once and reused for its repeats (otherwise the repeats would stop being
duplicates; fixed 2026-12-06).

Copied on 2026-12-06 from the field-day tools, which no longer exist: this is the only copy.
