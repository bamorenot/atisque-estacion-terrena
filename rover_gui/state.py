"""Estado de la telemetría: orientación, trayectoria, buffers para gráficas y estadísticas del enlace."""
from __future__ import annotations

import math
import time
from collections import deque

import numpy as np

from . import config as cfg
from .ahrs import Madgwick, quat_from_euler, quat_to_euler
from .protocol import Frame

EARTH_R = 6371000.0


def pressure_altitude(p_hpa: float) -> float:
    if not math.isfinite(p_hpa) or p_hpa <= 0:
        return math.nan
    return 44330.0 * (1.0 - (p_hpa / cfg.SEA_LEVEL_HPA) ** (1.0 / 5.255))


def align_mag(mx, my, mz):
    """Calibra el magnetómetro y lo lleva a los ejes del acelerómetro."""
    ox, oy, oz = cfg.MAG_OFFSET
    sx, sy, sz = cfg.MAG_SCALE
    mx, my, mz = (mx - ox) * sx, (my - oy) * sy, (mz - oz) * sz
    if cfg.MAG_ALIGN_MPU9250:
        return my, mx, -mz
    return mx, my, mz


class Track:
    """Recorrido GPS en metros locales (este, norte) respecto al primer fix."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.origin = None
        self.coslat = 1.0
        self.east: list[float] = []
        self.north: list[float] = []
        self.current = None            # (e, n) último fix
        self.lat = self.lon = math.nan
        self.distance = 0.0
        self.speed = 0.0
        self.course = math.nan         # rad, desde el este en sentido antihorario
        self._hist: deque = deque()

    def to_local(self, lat, lon):
        lat0, lon0 = self.origin
        e = math.radians(lon - lon0) * EARTH_R * self.coslat
        n = math.radians(lat - lat0) * EARTH_R
        return e, n

    def update(self, lat, lon, t):
        self.lat, self.lon = lat, lon
        if self.origin is None:
            self.origin = (lat, lon)
            self.coslat = math.cos(math.radians(lat))
        e, n = self.to_local(lat, lon)
        self.current = (e, n)

        if not self.east:
            self.east.append(e)
            self.north.append(n)
        else:
            de, dn = e - self.east[-1], n - self.north[-1]
            d = math.hypot(de, dn)
            if d >= cfg.TRACK_MIN_STEP_M:
                self.distance += d
                self.course = math.atan2(dn, de)
                self.east.append(e)
                self.north.append(n)

        self._hist.append((t, e, n))
        while self._hist and t - self._hist[0][0] > cfg.SPEED_WINDOW_S:
            self._hist.popleft()
        t0, e0, n0 = self._hist[0]
        if t - t0 > 0.5:
            self.speed = math.hypot(e - e0, n - n0) / (t - t0)
        elif len(self._hist) == 1:
            self.speed = 0.0


class TelemetryState:
    def __init__(self):
        self.reset()

    def reset(self):
        self.ahrs = Madgwick(cfg.MADGWICK_BETA)
        self.track = Track()
        self.last: Frame | None = None
        self.frames = 0
        self.errors = 0
        self.last_wall = None
        self._arrivals: deque = deque(maxlen=300)
        self._prev_t = None
        self.elapsed = 0.0             # tiempo de telemetría acumulado (s)
        self.roll = self.pitch = self.yaw = 0.0
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.heading = math.nan        # rumbo 0 = norte (horario)
        self.heading_src = ""
        self.slow = False              # telemetría lenta (> 0.5 s entre paquetes)
        self.gps_hist: deque = deque() # (monotonic, lat, lon) de los últimos 3 min
        self.altitude = math.nan
        n = int(cfg.PLOT_SECONDS * 60)
        self.buf_t = deque(maxlen=n)
        self.buf_acc = deque(maxlen=n)
        self.buf_gyr = deque(maxlen=n)
        self.buf_mag = deque(maxlen=n)

    # ------------------------------------------------------------------
    def add_error(self):
        self.errors += 1

    def process(self, f: Frame):
        wall = time.monotonic()
        self.frames += 1
        self.last = f
        self.last_wall = wall
        self._arrivals.append(wall)

        # --- paso de tiempo (del reloj del rover si existe, si no la hora del PC)
        t = f.t_ms / 1000.0 if math.isfinite(f.t_ms) else f.pc_time
        raw_dt = None
        if self._prev_t is not None and math.isfinite(t):
            raw_dt = t - self._prev_t
        self._prev_t = t
        # El rover real manda un paquete cada 3 s: integrar el giroscopio con muestras tan
        # espaciadas no sirve. En ese caso roll/pitch salen directo del acelerómetro y el
        # rumbo de la mejor fuente disponible.
        self.slow = raw_dt is None or raw_dt > 0.5
        dt = raw_dt if (raw_dt is not None and 0.0 < raw_dt < 0.25) else 0.05
        self.elapsed += dt if not self.slow else min(raw_dt or 0.0, 30.0)

        # --- GPS (antes que la orientación, porque da el rumbo)
        if f.gps_valid:
            self.track.update(f.lat, f.lon, self.elapsed)
            self.gps_hist.append((wall, f.lat, f.lon))
            while self.gps_hist and wall - self.gps_hist[0][0] > 180:
                self.gps_hist.popleft()
        self._update_heading(f)

        # --- orientación
        acc = (f.ax, f.ay, f.az)
        if all(math.isfinite(v) for v in acc):
            if self.slow:
                ax, ay, az = acc
                self.roll = math.degrees(math.atan2(ay, az))
                self.pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
                if math.isfinite(self.heading):
                    self.yaw = -self.heading
                self.q = quat_from_euler(math.radians(self.roll), math.radians(self.pitch),
                                         math.radians(self.yaw))
                self.ahrs.q = self.q.copy()
            else:
                bx, by, bz = cfg.GYRO_BIAS
                gyr = tuple(math.radians(v - b) if math.isfinite(v) else 0.0
                            for v, b in zip((f.gx, f.gy, f.gz), (bx, by, bz)))
                mag = align_mag(f.mx, f.my, f.mz) if f.mag_valid else None
                beta = (cfg.MADGWICK_BETA_INIT if self.elapsed < cfg.MADGWICK_INIT_SECONDS
                        else cfg.MADGWICK_BETA)
                self.ahrs.update(gyr, acc, mag, dt, beta)
                self.q = self.ahrs.q
                self.roll, self.pitch, self.yaw = quat_to_euler(self.q)

        # --- altitud barométrica
        self.altitude = f.alt_baro if math.isfinite(f.alt_baro) else pressure_altitude(f.pres)

        # --- buffers de gráficas
        self.buf_t.append(self.elapsed)
        self.buf_acc.append((f.ax, f.ay, f.az))
        self.buf_gyr.append((f.gx, f.gy, f.gz))
        self.buf_mag.append((f.mx, f.my, f.mz))

    # ------------------------------------------------------------------
    def _update_heading(self, f: Frame):
        """Rumbo: 1) el que calcula el rover (OR=), 2) recorrido GPS, 3) CRS del GPS, 4) el último."""
        tr = self.track
        if math.isfinite(f.fw_heading) and f.fw_heading >= 0:
            self.heading, self.heading_src = f.fw_heading % 360.0, "rover"
        elif tr.speed > 0.3 and math.isfinite(tr.course):
            self.heading, self.heading_src = (90.0 - math.degrees(tr.course)) % 360.0, "GPS"
        elif math.isfinite(f.gps_speed) and f.gps_speed > 1.5 and math.isfinite(f.gps_course):
            self.heading, self.heading_src = f.gps_course % 360.0, "GPS"
        elif math.isfinite(self.heading) and not self.heading_src.endswith("(último)"):
            self.heading_src += " (último)"

    def still_seconds(self) -> float:
        """Tiempo que el GPS lleva sin alejarse más de STILL_RADIUS_M de la última posición."""
        h = self.gps_hist
        if len(h) < 2:
            return 0.0
        t_last, lat, lon = h[-1]
        since = t_last
        for t, la, lo in reversed(h):
            e = math.radians(lo - lon) * EARTH_R * math.cos(math.radians(lat))
            n = math.radians(la - lat) * EARTH_R
            if math.hypot(e, n) > cfg.STILL_RADIUS_M:
                break
            since = t
        return time.monotonic() - since

    def gps_age(self) -> float:
        return time.monotonic() - self.gps_hist[-1][0] if self.gps_hist else math.inf

    def position(self):
        """(lat, lon) del último fix o None."""
        return (self.gps_hist[-1][1], self.gps_hist[-1][2]) if self.gps_hist else None

    @property
    def quaternion(self):
        return self.q

    @property
    def heading_deg(self) -> float:
        """Rumbo tipo brújula (0 = norte, 90 = este)."""
        return (-self.yaw) % 360.0

    def rate_hz(self) -> float:
        now = time.monotonic()
        recent = [t for t in self._arrivals if now - t < 30.0]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        return (len(recent) - 1) / span if span > 0 else 0.0

    def seconds_since_last(self) -> float:
        if self.last_wall is None:
            return math.inf
        return time.monotonic() - self.last_wall

    def plot_arrays(self):
        if not self.buf_t:
            return None
        t = np.fromiter(self.buf_t, float)
        t = t - t[-1]
        return t, np.array(self.buf_acc), np.array(self.buf_gyr), np.array(self.buf_mag)
