"""
Guest export (owner order, 2026-12-11): the ROS-free half of
guest_export_collector.py and guest_export_publisher.py -- the odom <-> GPS
anchor, what each export topic contains, the datagrams between the two
programs, and the checks of the ROS environment each must run in.

numpy and the standard library only.
"""

from __future__ import annotations

import ipaddress
import json
import math
import subprocess
from dataclasses import dataclass
from datetime import datetime, timezone

import numpy as np

GUEST_DOMAIN = 40
DEFAULT_PORT = 41040                    # 127.0.0.1 only
GUEST_NETWORK = "192.168.2.0/24"        # the Base Station network
LOCAL_FRAME = "odom_local_enu"
LARGE_VAR = 1.0e6                       # "not known" in a covariance matrix, m^2 or rad^2
CHI2_2_95 = 5.991464547107979
POLYGON_POINTS = 72
POSE_MAX_AGE_S = 0.5                    # a fix pairs with an odom younger than this (MCS store.on_gps)
VALID_STATUS = ("tracking", "coasting")

# ---------------------------------------------------------------------------
# The anchor: copied from BlueBoat-MCS mcs/core/geo.py, mcs/core/series.py and
# mcs/config/settings.py GeoConfig (CM-3: no import across modules).
# test/test_guest_export.py checks that the copy is bit-identical.
# ---------------------------------------------------------------------------
EARTH_RADIUS_M = 6378137.0


@dataclass
class GeoConfig:
    fit_window_s: float = 180.0
    min_pairs: int = 5
    refit_period_s: float = 5.0
    max_residual_m: float = 6.0


def latlon_to_local_en(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Equirectangular projection of (lat, lon) to metres east/north of (lat0, lon0)."""
    east = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    north = math.radians(lat - lat0) * EARTH_RADIUS_M
    return east, north


def local_en_to_latlon(east: float, north: float, lat0: float, lon0: float) -> tuple[float, float]:
    lat = lat0 + math.degrees(north / EARTH_RADIUS_M)
    lon = lon0 + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
    return lat, lon


class TimeSeries:
    """The part of mcs/core/series.py the anchor uses."""

    def __init__(self, dim: int, initial_capacity: int = 4096) -> None:
        self._dim = dim
        self._t = np.empty(initial_capacity, dtype=np.float64)
        self._v = np.empty((initial_capacity, dim), dtype=np.float64)
        self._n = 0

    def append(self, t: float, value) -> None:
        if self._n == len(self._t):
            self._grow()
        self._t[self._n] = t
        self._v[self._n] = value
        self._n += 1

    def window(self, t0: float, t1: float) -> tuple[np.ndarray, np.ndarray]:
        ts = self._t[: self._n]
        i0 = int(np.searchsorted(ts, t0, side="left"))
        i1 = int(np.searchsorted(ts, t1, side="right"))
        return ts[i0:i1], self._v[i0:i1]

    def _grow(self) -> None:
        cap = max(len(self._t) * 2, 4096)
        t = np.empty(cap, dtype=np.float64)
        v = np.empty((cap, self._dim), dtype=np.float64)
        t[: self._n] = self._t[: self._n]
        v[: self._n] = self._v[: self._n]
        self._t, self._v = t, v


@dataclass
class GeoFit:
    """EN = world + t: a pure translation (both frames have east/north axes)."""

    tx: float
    ty: float
    lat0: float
    lon0: float
    rms_m: float
    n_pairs: int

    def world_to_latlon(self, x: float, y: float) -> tuple[float, float]:
        return local_en_to_latlon(x + self.tx, y + self.ty, self.lat0, self.lon0)


class GeoReferencer:
    """Accumulates (world XY, GPS) pairs and maintains the translation estimate."""

    def __init__(self, cfg: GeoConfig | None = None) -> None:
        self._cfg = cfg or GeoConfig()
        self._pairs = TimeSeries(dim=4)  # x, y, east, north
        self._lat0: float | None = None
        self._lon0: float | None = None
        self._fit: GeoFit | None = None
        self._last_fit_t: float = -1e18

    @property
    def fit(self) -> GeoFit | None:
        return self._fit

    @property
    def is_valid(self) -> bool:
        return (
            self._fit is not None
            and self._fit.n_pairs >= self._cfg.min_pairs
            and self._fit.rms_m <= self._cfg.max_residual_m
        )

    def add_pair(self, t: float, x: float, y: float, lat: float, lon: float) -> None:
        """Feed a GPS fix with the concurrent odom position (called at GPS rate)."""
        if lat == 0.0 and lon == 0.0:  # NavSatFix with no fix
            return
        if self._lat0 is None:
            self._lat0, self._lon0 = lat, lon
        east, north = latlon_to_local_en(lat, lon, self._lat0, self._lon0)
        self._pairs.append(t, (x, y, east, north))
        supported = self._fit is not None and self._fit.n_pairs >= self._cfg.min_pairs
        if not supported or t - self._last_fit_t >= self._cfg.refit_period_s:
            self._last_fit_t = t
            self._refit(t)

    def _refit(self, now: float) -> None:
        ts, vs = self._pairs.window(now - self._cfg.fit_window_s, now + 1.0)
        if len(ts) == 0:
            return
        offsets = vs[:, 2:4] - vs[:, 0:2]          # EN - world, per pair
        t_est = np.median(offsets, axis=0)          # robust to GPS glitches
        residual = offsets - t_est
        err = np.hypot(residual[:, 0], residual[:, 1])
        rms = float(np.median(err) * 1.4826)
        assert self._lat0 is not None and self._lon0 is not None
        self._fit = GeoFit(
            tx=float(t_est[0]), ty=float(t_est[1]),
            lat0=self._lat0, lon0=self._lon0, rms_m=rms, n_pairs=len(ts),
        )


class Anchor:
    """The anchor as the station feeds it (MCS store.on_odom / on_gps): one pair per
    fix, with the latest odom if it is younger than POSE_MAX_AGE_S. Times: one
    monotonic clock."""

    def __init__(self) -> None:
        self.geo = GeoReferencer()
        self._pose = None               # (t, x, y)

    def on_odom(self, t, x, y):
        self._pose = (t, x, y)

    def on_gps(self, t, lat, lon):
        if lat == 0.0 and lon == 0.0:
            return
        # a NaN fix would become the projection origin of the whole session
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return
        if self._pose is not None and (t - self._pose[0]) < POSE_MAX_AGE_S:
            self.geo.add_pair(t, self._pose[1], self._pose[2], lat, lon)

    @property
    def fit(self):
        """The GeoFit while it passes the station's quality gate, else None."""
        return self.geo.fit if self.geo.is_valid else None


# ---------------------------------------------------------------------------
# strict JSON (as pinger_estimator._string): non-finite <-> null
# ---------------------------------------------------------------------------

def finite(obj):
    """obj with every non-finite float replaced by None."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: finite(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [finite(v) for v in obj]
    return obj


def dumps(obj):
    return json.dumps(finite(obj), default=float, allow_nan=False)


def nan(v):
    """A number of a datagram back into a message field: null -> NaN."""
    return math.nan if v is None else float(v)


def number(v):
    """A finite float, or None."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    return float(v) if math.isfinite(v) else None


def stamp_of(t):
    """Epoch seconds -> (sec, nanosec)."""
    ns = round(float(t) * 1e9)
    return ns // 10**9, ns % 10**9


# ---------------------------------------------------------------------------
# what the pinger topics contain
# ---------------------------------------------------------------------------

def estimate_xy(est):
    x, y = number(est.get("x")), number(est.get("y"))
    return None if x is None or y is None else (x, y)


def estimate_cov(est):
    """[var_e, cov_en, var_n], or None."""
    c = est.get("cov")
    if not isinstance(c, (list, tuple)) or len(c) != 3:
        return None
    c = [number(v) for v in c]
    return None if None in c else c


def pose_covariance(cov):
    """6x6 row-major (x y z rx ry rz): the x/y block known, the rest large."""
    out = [0.0] * 36
    for i in range(6):
        out[7 * i] = LARGE_VAR
    if cov is not None:
        out[0], out[1], out[6], out[7] = cov[0], cov[1], cov[1], cov[2]
    return out


def navsat_covariance(cov):
    """3x3 row-major ENU, m^2: the east/north block known, up large."""
    if cov is None:
        return [LARGE_VAR, 0.0, 0.0, 0.0, LARGE_VAR, 0.0, 0.0, 0.0, LARGE_VAR]
    return [cov[0], cov[1], 0.0, cov[1], cov[2], 0.0, 0.0, 0.0, LARGE_VAR]


def ellipse_polygon(x, y, a, b, theta, n=POLYGON_POINTS):
    """n points (east, north) of the ellipse, local metres."""
    c, s = math.cos(theta), math.sin(theta)
    out = []
    for k in range(n):
        t = 2.0 * math.pi * k / n
        out.append((x + a * c * math.cos(t) - b * s * math.sin(t),
                    y + a * s * math.cos(t) + b * c * math.sin(t)))
    return out


def pinger_local(est, t):
    """pinger/local, or None while the estimate has no position."""
    xy = estimate_xy(est)
    if xy is None:
        return None
    return {"topic": "pinger/local", "stamp": stamp_of(t), "x": xy[0], "y": xy[1],
            "z": number(est.get("depth")), "cov": pose_covariance(estimate_cov(est))}


def pinger_position(est, t, fit):
    """pinger/position; None without an anchor."""
    if fit is None:
        return None
    xy, cov = estimate_xy(est), estimate_cov(est)
    out = {"topic": "pinger/position", "stamp": stamp_of(t), "fix": False, "lat": None, "lon": None,
           "cov": navsat_covariance(None)}
    if xy is not None and est.get("status") in VALID_STATUS:
        lat, lon = fit.world_to_latlon(*xy)
        out.update(fix=True, lat=lat, lon=lon, cov=navsat_covariance(cov))
    return out


def pinger_ellipse(est, t, fit):
    """The ellipse JSON: a, b, theta and cov are the estimate's own, never recomputed."""
    xy = estimate_xy(est)
    ell = est.get("ellipse") if isinstance(est.get("ellipse"), dict) else {}
    a, b, theta = (number(ell.get(k)) for k in ("a", "b", "theta"))
    latlon = polygon = None
    if xy is not None and fit is not None:
        latlon = list(fit.world_to_latlon(*xy))
        if None not in (a, b, theta):
            polygon = [list(fit.world_to_latlon(*p)) for p in ellipse_polygon(*xy, a, b, theta)]
    payload = {
        "schema": "blueboat_export_ellipse/1",
        "stamp_utc": datetime.fromtimestamp(t, timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z"),
        "stamp_epoch_s": t,
        "status": est.get("status"),
        "fix_age_s": number(est.get("fix_age")),
        "confidence": 0.95,
        "chi2_2dof": CHI2_2_95,
        "center_local": None if xy is None else list(xy),
        "center_latlon": latlon,
        "semi_major_m": a,
        "semi_minor_m": b,
        "theta_rad_ccw_from_east": theta,
        # an axis has no sense: compass bearing in [0, 180)
        "major_axis_azimuth_deg_from_north": None if theta is None else (90.0 - math.degrees(theta)) % 180.0,
        "cov_en_m2": estimate_cov(est),
        "polygon_latlon": polygon,
    }
    return {"topic": "pinger/ellipse", "json": payload}


def frame_origin(t, fit):
    """frame_origin: the latitude and longitude of local (0, 0); None without an anchor."""
    if fit is None:
        return None
    lat, lon = fit.world_to_latlon(0.0, 0.0)
    return {"topic": "frame_origin", "stamp": stamp_of(t), "lat": lat, "lon": lon}


def from_estimate(text, now, fit):
    """The datagrams of one /blueboat/pinger/estimate message. Stamp: its `t`."""
    est = json.loads(text)
    if not isinstance(est, dict):
        raise ValueError("the estimate is not a JSON object")
    t = number(est.get("t"))
    if t is None:
        t = now
    out = (pinger_local(est, t), pinger_position(est, t, fit), pinger_ellipse(est, t, fit))
    return [m for m in out if m is not None]


# ---------------------------------------------------------------------------
# the ROS environment each program must run in
# ---------------------------------------------------------------------------

def collector_env_error(env, domain):
    """Why the collector must not start, or None."""
    rng = env.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "")
    if rng != "LOCALHOST":
        return f"ROS_AUTOMATIC_DISCOVERY_RANGE is {rng or 'not set'}: the collector only runs with LOCALHOST"
    if domain == GUEST_DOMAIN:
        return f"ROS_DOMAIN_ID is {GUEST_DOMAIN}, the guest's domain: the collector only runs in ours"
    return None


def publisher_env_error(env, domain, test_domain=None):
    """Why the publisher must not publish, or None. test_domain (--domain, tests): that
    domain, on LOCALHOST."""
    want = (GUEST_DOMAIN, "SUBNET") if test_domain in (None, GUEST_DOMAIN) else (test_domain, "LOCALHOST")
    got = (domain, env.get("ROS_AUTOMATIC_DISCOVERY_RANGE", ""))
    if got != want:
        return (f"ROS domain {got[0]} / {got[1] or 'range not set'}: the publisher only runs "
                f"in domain {want[0]} / {want[1]}")
    return None


def domain_of(env):
    """The ROS domain an environment gives (rcl's default is 0)."""
    try:
        return int(env.get("ROS_DOMAIN_ID", "") or 0)
    except ValueError:
        return 0


# ---------------------------------------------------------------------------
# the publisher's network interface
# ---------------------------------------------------------------------------

def pick_address(ip_json, network=GUEST_NETWORK):
    """This PC's IPv4 address in `network`, from `ip -j -4 addr`, or None."""
    net = ipaddress.ip_network(network)
    for link in json.loads(ip_json):
        for info in link.get("addr_info", []):
            if ipaddress.ip_address(info["local"]) in net:
                return info["local"]
    return None


def guest_address(network=GUEST_NETWORK):
    try:
        r = subprocess.run(["ip", "-j", "-4", "addr"], capture_output=True, text=True, timeout=5)
        return pick_address(r.stdout, network)
    except (OSError, ValueError, subprocess.TimeoutExpired):
        return None


def fastdds_profile(address):
    """A Fast DDS profile that uses the interface of `address` and no other."""
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>guest_udp</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>{address}</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="guest_export" is_default_profile="true">
    <rtps>
      <useBuiltinTransports>false</useBuiltinTransports>
      <userTransports><transport_id>guest_udp</transport_id></userTransports>
    </rtps>
  </participant>
</profiles>
"""
