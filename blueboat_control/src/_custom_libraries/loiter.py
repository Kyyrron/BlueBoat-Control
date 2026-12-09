#!/usr/bin/env python3
r"""
Keep-location: a port of ArduPilot Rover's LOITER (and of the GUIDED drive that
precedes it) for the two-thruster BlueBoat, run on the laptop.

ROS-FREE BY CONSTRUCTION -- numpy and the stdlib only (plus thrust_limits, which
is ROS-free too). master_control calls it for every point it holds: a manual
target (and the station's "hold where released" after the arrow keys), the
replanner's awaiting-hold and the pinger hold. Replaced the old
manual_keep_location / solve_LoS(keep_location=True) law on 2026-12-06
(owner order); why that law failed in the field is BlueBoat-Control
.claude/src-thrust-detail.md "Keep-location".

WHAT IS ARDUPILOT'S (Rover/mode_loiter.cpp, mode.cpp, AR_WPNav, AR_AttitudeControl)
---------------------------------------------------------------------------------
* Outside the loiter radius R the desired speed is proportional to the distance
  to the circle, capped:          u_d = min((d - R) * speed_gain, speed_max)
  and the desired heading is the bearing to the point. If the point is more than
  90 deg off the bow the boat REVERSES toward it (LOIT_TYPE 0) instead of turning
  round; type 1 is forward only. The speed is then scaled by the heading error:
  u_d *= 1 - 0.5 * min(1, |yaw err| / 90 deg).
* Inside R the desired speed is slewed to zero and the desired heading is HELD
  at its last value -- never the bearing to a point the boat is sitting on (whose
  direction is GPS noise: the old law spun the boat at full thrust on it).
* Speed and heading are cascades with feedback on the MEASURED surge speed and
  yaw rate: desired speed (accel/decel limited) -> speed loop (feed-forward + PI)
  -> surge force; heading error -> turn-rate demand (limited) -> rate loop
  (feed-forward + PI) -> yaw moment. Below the stop speed with a zero demand the
  surge output is zero (Rover's "stopped"), so the boat does not hunt.
* A new, distant point is first DRIVEN to, as Rover's GUIDED / wp_nav does before
  a boat loiters at its destination: forward only, speed min(speed_max,
  speed_gain * d, sqrt(2 * decel * d)) so it can stop at the point, and a
  skid-steer PIVOT (zero speed, turn in place) while the heading error exceeds
  pivot_angle (WP_PIVOT_ANGLE). The hold starts once inside arrive_radius (or
  when the boat passes the point).

WHAT IS OURS
------------
* Thrust units. The loops output commanded Newtons (X surge, N yaw moment) and
  are split by the allocation of thrust_limits/master_control: f = X/2 +- N/(2a),
  a = 0.295 m, then ONE uniform scale factor to thrust_limit. The feed-forwards
  are the identified plant's steady state in commanded Newtons
  (docs/PARAMETER_REGISTER.md; 2026-12-04 field bag cross-check).
* Bandwidths are chosen for the laptop loop: odometry ~4 Hz with ~0.3 s delay on
  the real boat, not ArduPilot's 50 Hz gyro. Hence a slower heading P than
  ATC_STR_ANG_P's 2.0 default.
* Hysteresis where field noise would chatter: the reverse decision (90 deg +-
  reverse_hysteresis) and the pivot exit (pivot_exit_angle).
* Integrators freeze while the thruster pair saturates (anti-windup), are
  clamped, and reset on a new point or a phase change.
"""

import math

import numpy as np

import thrust_limits as tl


def wrap(angle):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


#: Every knob, with its default. master_control declares each as a ROS
#: parameter named `loiter_<key>` with this default (one source of truth).
DEFAULTS = dict(
    # -- position (mode_loiter / wp_nav) --
    radius=2.0,              # m      LOIT_RADIUS: hold circle
    speed_gain=0.5,          # 1/s    LOIT_SPEED_GAIN: desired speed per metre outside R
    speed_max=1.0,           # m/s    WP_SPEED: cap of every desired speed
    type=0,                  # -      LOIT_TYPE: 0 forward or reverse, 1 forward only
    reverse_hysteresis=0.35, # rad    keep the chosen direction until |err| crosses 90 deg +- this
    arrive_radius=1.0,       # m      the drive to a new point ends here (WP_RADIUS role)
    pivot_angle=1.05,        # rad    WP_PIVOT_ANGLE (60 deg): beyond it, turn in place
    pivot_exit_angle=0.35,   # rad    a pivot ends below this heading error (20 deg)
    # -- speed (AR_AttitudeControl throttle) --
    accel_max=0.5,           # m/s^2  ATC_ACCEL_MAX: desired-speed slew, speeding up
    decel_max=0.5,           # m/s^2  ATC_DECEL_MAX: desired-speed slew, slowing down
    stop_speed=0.1,          # m/s    ATC_STOP_SPEED: below it with zero demand, zero surge
    speed_ff=20.0,           # N/(m/s)^2  steady commanded surge = speed_ff * u|u|
    speed_kp=20.0,           # N/(m/s)
    speed_ki=5.0,            # N/m    (integral of the speed error)
    speed_imax=10.0,         # N      integrator clamp
    # -- heading (AR_AttitudeControl steering) --
    ang_p=0.8,               # 1/s    ATC_STR_ANG_P: turn-rate demand per rad of heading error
    rate_max=0.6,            # rad/s  ATC_STR_RAT_MAX
    rate_accel_max=1.5,      # rad/s^2 ATC_STR_ACC_MAX: turn-rate demand slew
    rate_ff=11.0,            # N*m/(rad/s)  steady commanded yaw moment per rad/s
    rate_kp=10.0,            # N*m/(rad/s)
    rate_ki=4.0,             # N*m/rad
    rate_imax=4.0,           # N*m    integrator clamp
)

APPROACH, HOLD = 'approach', 'holding'


class Loiter:
    """Hold (and first drive to) one world point. update() every control tick."""

    def __init__(self, dt, thrust_limit, arm=0.295, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"unknown loiter parameter(s): {sorted(unknown)}")
        self.p = dict(DEFAULTS, **params)
        if int(self.p['type']) not in (0, 1):
            raise ValueError("loiter type must be 0 (forward or reverse) or 1 (forward only)")
        self.dt = float(dt)
        self.limit = float(thrust_limit)
        self.arm = float(arm)
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        """Forget the point: the next update() starts afresh."""
        self.point = None
        self.phase = None
        self.psi_d = None        # desired heading (held inside R)
        self.u_d = 0.0           # slewed desired speed
        self.r_d = 0.0           # slewed turn-rate demand
        self.reverse = False     # holding: driving backwards toward the point
        self.pivot = False       # approach: turning in place
        self.stopped = False
        self.i_u = 0.0
        self.i_r = 0.0
        self.events = []         # (kind, text) since the last update, for the caller's logger
        self.last = {}           # diagnostics of the last tick

    def _start(self, point, state):
        x, y, psi, u = state[0], state[1], state[2], state[3]
        d = math.hypot(point[0] - x, point[1] - y)
        self.point = (float(point[0]), float(point[1]))
        self.psi_d = float(psi)
        self.u_d = float(u)      # no step: the demand starts at the measured speed
        self.r_d = 0.0
        self.reverse = self.pivot = self.stopped = False
        self.i_u = self.i_r = 0.0
        if d <= self.p['radius']:
            self._set_phase(HOLD, f"holding at {d:.2f} m, heading {math.degrees(psi):.0f} deg")
        else:
            self._set_phase(APPROACH, f"driving to the point, {d:.1f} m away")

    def _set_phase(self, phase, text):
        if phase != self.phase:
            self.i_u = self.i_r = 0.0
        self.phase = phase
        self.events.append((phase, text))

    # ----------------------------------------------------------------- update
    def update(self, point, state):
        """
        point : (x, y) world, metres. A different point restarts the hold.
        state : [x, y, psi, u, v, r] -- world pose (local ENU, yaw absolute
                ENU) and BODY surge / sway / yaw rate (odometry twist, N3).
        Returns [right, left] commanded thrust, N, uniformly scaled to the limit.
        """
        p = self.p
        self.events = []
        if (self.point is None or abs(point[0] - self.point[0]) > 1e-3
                or abs(point[1] - self.point[1]) > 1e-3):
            self._start(point, state)

        x, y, psi, u, r = (float(state[0]), float(state[1]), float(state[2]),
                           float(state[3]), float(state[5]))
        dx, dy = self.point[0] - x, self.point[1] - y
        d = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)

        # -- position: desired speed and heading ------------------------------
        if self.phase == APPROACH:
            err = wrap(bearing - psi)
            passed = abs(err) > math.pi / 2 and d <= p['radius']
            if d <= p['arrive_radius'] or passed:
                self._set_phase(HOLD, f"arrived at {d:.2f} m - holding, "
                                      f"heading {math.degrees(self.psi_d):.0f} deg")
            else:
                self.psi_d = bearing
                if self.pivot and abs(err) < p['pivot_exit_angle']:
                    self.pivot = False
                elif not self.pivot and abs(err) > p['pivot_angle']:
                    self.pivot = True
                    self.events.append(('pivot', f"pivoting toward the point "
                                                 f"({math.degrees(err):.0f} deg off the bow)"))
                if self.pivot:
                    target_speed = 0.0
                else:
                    target_speed = min(p['speed_max'], p['speed_gain'] * d,
                                       math.sqrt(2.0 * p['decel_max'] * d))
                    target_speed *= 1.0 - 0.5 * min(1.0, abs(err) / (math.pi / 2))

        if self.phase == HOLD:
            self.pivot = False
            if d > p['radius']:
                if self.last.get('inside', True):
                    self.events.append(('outside', f"pushed {d:.2f} m off - returning"))
                err = wrap(bearing - psi)
                if int(p['type']) == 0:
                    lim = math.pi / 2 + (-p['reverse_hysteresis'] if self.reverse
                                         else p['reverse_hysteresis'])
                    self.reverse = abs(err) > lim
                else:
                    self.reverse = False
                self.psi_d = wrap(bearing + math.pi) if self.reverse else bearing
                err = wrap(self.psi_d - psi)
                target_speed = min((d - p['radius']) * p['speed_gain'], p['speed_max'])
                target_speed *= 1.0 - 0.5 * min(1.0, abs(err) / (math.pi / 2))
                if self.reverse:
                    target_speed = -target_speed
                inside = False
            else:
                target_speed = 0.0     # psi_d held at its last value
                inside = True
        else:
            inside = False

        # -- speed: slewed demand, then feed-forward + PI on the measured surge --
        if abs(target_speed) > abs(self.u_d) and target_speed * self.u_d >= 0.0:
            step = p['accel_max'] * self.dt
        else:
            step = p['decel_max'] * self.dt
        self.u_d += float(np.clip(target_speed - self.u_d, -step, step))

        if target_speed == 0.0 and abs(self.u_d) <= p['decel_max'] * self.dt:
            self.u_d = 0.0
        self.stopped = self.u_d == 0.0 and abs(u) < p['stop_speed']

        e_u = self.u_d - u
        if self.stopped:
            X = 0.0
            self.i_u = 0.0
        else:
            X = p['speed_ff'] * self.u_d * abs(self.u_d) + p['speed_kp'] * e_u + self.i_u

        # -- heading: rate demand, then feed-forward + PI on the measured yaw rate --
        e_psi = wrap(self.psi_d - psi)
        r_target = float(np.clip(p['ang_p'] * e_psi, -p['rate_max'], p['rate_max']))
        rstep = p['rate_accel_max'] * self.dt
        self.r_d += float(np.clip(r_target - self.r_d, -rstep, rstep))
        e_r = self.r_d - r
        N = p['rate_ff'] * self.r_d + p['rate_kp'] * e_r + self.i_r

        # -- allocation: one uniform scale factor to the limit (never per side) --
        raw = np.array([X / 2.0 + N / (2.0 * self.arm), X / 2.0 - N / (2.0 * self.arm)])
        thrust, scale = tl.scale_to_limit(raw, self.limit)
        saturated = scale < 1.0

        # -- integrators: frozen while saturated (anti-windup), clamped --
        if not saturated:
            if not self.stopped:
                self.i_u = float(np.clip(self.i_u + p['speed_ki'] * e_u * self.dt,
                                         -p['speed_imax'], p['speed_imax']))
            self.i_r = float(np.clip(self.i_r + p['rate_ki'] * e_r * self.dt,
                                     -p['rate_imax'], p['rate_imax']))

        self.last = dict(d=d, phase=self.phase, inside=inside, u_d=self.u_d, r_d=self.r_d,
                         psi_d=self.psi_d, X=X, N=N, saturated=saturated,
                         reverse=self.reverse, pivot=self.pivot, stopped=self.stopped)
        return [float(thrust[0]), float(thrust[1])]
