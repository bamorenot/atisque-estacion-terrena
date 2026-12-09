"""Fuentes de telemetría (hilos) y grabador CSV.

- SerialSource: lee y escribe el puerto serial del LoRa de tierra (TTL-USB).
- SimulatorSource: rover virtual que imita el firmware ATISQUE (telemetría cada 3 s,
  CAL START/END, TARGET, seguridad y navegación) para probar la interfaz sin hardware.
- ReplaySource: reproduce una grabación CSV hecha con Recorder.
"""
from __future__ import annotations

import csv
import math
import os
import queue
import random
import re
import time
from datetime import datetime, timezone

import serial
import serial.tools.list_ports
from pyqtgraph.Qt import QtCore

from . import config as cfg
from .protocol import CSV_COLUMNS, Frame, ParseError, parse_line


def list_serial_ports():
    """[(dispositivo, descripción)]"""
    return [(p.device, p.description) for p in serial.tools.list_ports.comports()]


class SourceThread(QtCore.QThread):
    frame_received = QtCore.Signal(object)
    bad_frame = QtCore.Signal(str)
    status = QtCore.Signal(str)
    raw_line = QtCore.Signal(str)        # toda línea recibida del módulo (consola)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._running = True

    def stop(self):
        self._running = False
        self.wait(3000)

    def send_line(self, line: str) -> bool:   # las fuentes sin transmisión devuelven False
        return False

    def _handle_line(self, text: str):
        try:
            frame = parse_line(text)
        except ParseError as exc:
            self.bad_frame.emit(f"{exc}: {text.strip()[:80]}")
            return
        if frame is not None:
            frame.pc_time = time.time()
            self.frame_received.emit(frame)


# ---------------------------------------------------------------------------
class SerialSource(SourceThread):
    def __init__(self, port: str, baud: int, parent=None):
        super().__init__(parent)
        self.port = port
        self.baud = baud
        self._tx: queue.Queue = queue.Queue()
        self._open = False

    def send_line(self, line: str) -> bool:
        if not (self._running and self._open):
            return False
        self._tx.put(line)
        return True

    def run(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.05)
        except serial.SerialException as exc:
            hint = (" — ¿está abierto en otra ventana de la interfaz o en el monitor de Arduino?"
                    if "denied" in str(exc).lower() or "acceso" in str(exc).lower() else "")
            self.status.emit(f"No se pudo abrir {self.port}: {exc}{hint}")
            return
        self._open = True
        self.status.emit(f"Conectado a {self.port} @ {self.baud} baudios")
        buf = bytearray()
        try:
            while self._running:
                # --- transmitir (el LoRa de tierra espera CR+LF)
                while True:
                    try:
                        out = self._tx.get_nowait()
                    except queue.Empty:
                        break
                    ser.write(out.encode("ascii", errors="replace") + b"\r\n")
                    ser.flush()
                # --- recibir sin cortar líneas a la mitad
                data = ser.read(ser.in_waiting or 1)
                if not data:
                    continue
                buf += data
                while b"\n" in buf:
                    raw, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    text = raw.decode("ascii", errors="replace").strip("\r\x00")
                    if text.strip():
                        self.raw_line.emit(text)
                        self._handle_line(text)
                if len(buf) > 4096:
                    buf.clear()
        except serial.SerialException as exc:
            self.status.emit(f"Se perdió la conexión con {self.port}: {exc}")
        finally:
            self._open = False
            ser.close()


# ---------------------------------------------------------------------------
def _norm360(a):
    return a % 360.0


def _norm180(a):
    return (a + 180.0) % 360.0 - 180.0


_TARGET_RE = re.compile(r"^ATQ\|TARGET\|LAT=([-+]?\d+(?:\.\d*)?)\|LON=([-+]?\d+(?:\.\d*)?)\|ID=(\d+)$")
_CAL_RE = re.compile(r"^ATQ\|CAL\|(START|END)\|ID=(\d+)$")


class SimRover:
    """Rover virtual con la misma lógica de freertos.c (calibración, diana, seguridad)."""

    R = 6371000.0

    def __init__(self, origin=cfg.SIM_ORIGIN):
        self.lat0, self.lon0 = origin
        self.coslat = math.cos(math.radians(self.lat0))
        self.t = 0.0
        self.north = self.east = 0.0
        self.heading = random.uniform(0, 360)        # rumbo real (0 = norte, horario)
        self.v = 0.0
        self.turn = 0.0                               # °/s horario
        self.gyro_rel = 0.0                           # integral del giroscopio (antihorario +)
        self.gps_err = [0.0, 0.0]
        self.gps = None                               # (lat, lon) con ruido
        self.inbox: list[tuple[float, str]] = []      # (t_llegada, mensaje)
        self.next_nav = 1.0
        # --- variables del firmware
        self.cal_hist: list[tuple[float, float, float]] = []
        self.cal_state = 0
        self.cal_running = False
        self.cal_t0 = 0.0
        self.cal_start = None
        self.cal_gyro0 = 0.0
        self.ref_state = 0
        self.ref_t = 0.0
        self.ref_geo = 0.0
        self.ref_gyro = 0.0
        self.target = None
        self.target_state = 0
        self.last_id = 0
        self.dist = -1.0
        self.bearing = 0.0
        self.orient = math.nan
        self.safety = 1
        self.action = 255
        self.pings = 0
        # --- persona que camina el rover durante la calibración
        self.walk_from = None
        self.walk_left = 0.0

    # ---------------------------------------------------------------- utilidades
    def latlon(self, n, e):
        return (self.lat0 + math.degrees(n / self.R),
                self.lon0 + math.degrees(e / (self.R * self.coslat)))

    def local(self, lat, lon):
        return (math.radians(lat - self.lat0) * self.R,
                math.radians(lon - self.lon0) * self.R * self.coslat)

    @property
    def gyro_ready(self):
        return self.t > 4.5

    def deliver(self, payload: str, t_arrival: float):
        self.inbox.append((t_arrival, payload))

    # ---------------------------------------------------------------- física
    def step(self, dt):
        self.t += dt
        # persona caminando (calibración)
        if self.walk_from is not None and self.t >= self.walk_from:
            if self.walk_left > 0:
                self.v, self.turn = 1.3, 0.0
                self.walk_left -= self.v * dt
            else:
                self.v = 0.0
                self.walk_from = None
        elif self.walk_from is None:
            self._apply_action()
        self.heading = _norm360(self.heading + self.turn * dt)
        self.gyro_rel += (-self.turn + 0.03) * dt       # 0.03 °/s de deriva residual
        h = math.radians(self.heading)
        self.north += self.v * math.cos(h) * dt
        self.east += self.v * math.sin(h) * dt
        for i in range(2):
            self.gps_err[i] = 0.97 * self.gps_err[i] + random.gauss(0, 0.12)
        if self.t > 3.0:
            self.gps = self.latlon(self.north + self.gps_err[0], self.east + self.gps_err[1])
        if self.t >= self.next_nav:
            self.next_nav += 1.0
            self._nav_cycle()

    def _apply_action(self):
        a = self.action
        if a == 0:
            self.v, self.turn = 0.5, 0.0
        elif a == 1:
            self.v, self.turn = -0.4, 0.0
        elif a == 2:
            self.v, self.turn = 0.2, -35.0
        elif a == 3:
            self.v, self.turn = 0.2, 35.0
        else:
            self.v, self.turn = 0.0, 0.0

    # ---------------------------------------------------------------- NavTask (1 Hz)
    def _nav_cycle(self):
        t = self.t
        msgs = [m for ta, m in self.inbox if ta <= t]
        self.inbox = [(ta, m) for ta, m in self.inbox if ta > t]
        gps_ok = self.gps is not None
        if gps_ok:
            self.cal_hist.append((t, *self.gps))
            self.cal_hist = self.cal_hist[-6:]
        for m in msgs:
            if m.startswith("ATQ|TARGET|"):
                self._cmd_target(m)
            elif m.startswith("ATQ|CAL|"):
                self._cmd_cal(m, t)
            elif m == "ATQ|PING":
                self.pings += 1

        # orientación estimada (referencia + giroscopio)
        if self.ref_state == 1 and self.gyro_ready:
            self.orient = _norm360(self.ref_geo - (self.gyro_rel - self.ref_gyro))
        else:
            self.orient = math.nan

        if self.target and gps_ok:
            n0, e0 = self.local(*self.gps)
            n1, e1 = self.local(*self.target)
            self.dist = math.hypot(n1 - n0, e1 - e0)
            self.bearing = _norm360(math.degrees(math.atan2(e1 - e0, n1 - n0)))
        else:
            self.dist = -1.0

        # seguridad (mismo orden que freertos.c)
        if not gps_ok:
            s = 1
        elif self.target is None or self.dist < 0:
            s = 2
        elif self.ref_state != 1 or t - self.ref_t > cfg.REF_VALID_S or not self.gyro_ready:
            s = 3
        elif self.dist <= cfg.TARGET_ARRIVAL_M:
            s = 5
        elif self.dist > cfg.FW_TARGET_MAX_M:
            s = 6
        else:
            s = 0
        self.safety = s
        if s == 0 and self.walk_from is None:
            rel = _norm180(self.orient - self.bearing)    # + = diana a la izquierda
            self.action = 0 if abs(rel) < 20 else (2 if rel > 0 else 3)
        else:
            self.action = 255

    def _cmd_target(self, m):
        mt = _TARGET_RE.match(m)
        ok = False
        if mt:
            lat, lon, i = float(mt.group(1)), float(mt.group(2)), int(mt.group(3))
            ok = 1 <= i <= 65535 and -90 <= lat <= 90 and -180 <= lon <= 180
        if ok:
            self.target = (lat, lon)
            self.target_state = 1
            self.last_id = i
        else:
            self.target = None                 # fallo seguro: borra la diana (así funciona el STOP)
            self.target_state = 2

    def _cal_avg(self, t):
        h = self.cal_hist
        if len(h) < 6 or any(t - ti > 15.0 for ti, _, _ in h):
            return None
        lat = sum(p[1] for p in h) / 6
        lon = sum(p[2] for p in h) / 6
        n0, e0 = self.local(lat, lon)
        spread = max(math.hypot(*(a - b for a, b in zip(self.local(p[1], p[2]), (n0, e0)))) for p in h)
        return (lat, lon) if spread <= 5.0 else None

    def _cmd_cal(self, m, t):
        mc = _CAL_RE.match(m)
        if not mc or int(mc.group(2)) == 0:
            self.cal_state = 7
            self.cal_running = False
        else:
            self.last_id = int(mc.group(2))
            avg = self._cal_avg(t)
            if mc.group(1) == "START":
                self.cal_running = False
                self.ref_state = 0
                if avg is None:
                    self.cal_state = 3
                elif not self.gyro_ready:
                    self.cal_state = 6
                else:
                    self.cal_start, self.cal_t0 = avg, t
                    self.cal_gyro0 = self.gyro_rel
                    self.cal_running = True
                    self.cal_state = 1
                    # la "persona" camina 16 m en línea recta y se detiene
                    self.walk_from, self.walk_left = t + 2.0, 16.0
            else:
                if not self.cal_running:
                    self.cal_state = 4
                elif avg is None:
                    self.cal_state = 3
                elif not self.gyro_ready:
                    self.cal_state = 6
                else:
                    n0, e0 = self.local(*self.cal_start)
                    n1, e1 = self.local(*avg)
                    d = math.hypot(n1 - n0, e1 - e0)
                    turn = abs(_norm180(self.gyro_rel - self.cal_gyro0))
                    if d < 0.5 or d > 50 or not (5 <= t - self.cal_t0 <= 120):
                        self.cal_state = 5
                    elif turn > 45:
                        self.cal_state = 8
                    else:
                        self.ref_geo = _norm360(math.degrees(math.atan2(e1 - e0, n1 - n0)))
                        self.ref_gyro = self.gyro_rel
                        self.ref_t = t
                        self.ref_state = 1
                        self.cal_state = 2
                self.cal_running = False
        if self.cal_state >= 3:
            self.ref_state = 2

    # ---------------------------------------------------------------- telemetría (Bridge_Manager.c)
    def telemetry(self) -> str:
        alt = cfg.SIM_ALTITUDE_M + random.gauss(0, 0.2)
        pres = cfg.SEA_LEVEL_HPA * (1 - alt / 44330.0) ** 5.255
        gz = -self.turn + random.gauss(0, 0.6)
        fix = self.gps is not None
        lat, lon = self.gps if fix else (0, 0)
        now = datetime.now(timezone.utc)
        moving = abs(self.v) > 0.3
        f = [
            "CS", "ST=1",
            f"AX={random.gauss(0.02 * self.v, 0.03):.2f}", f"AY={random.gauss(0, 0.03):.2f}",
            f"AZ={random.gauss(1.06, 0.03):.2f}",
            f"GX={random.gauss(0, 0.8):.2f}", f"GY={random.gauss(2.8, 0.8):.2f}", f"GZ={gz:.2f}",
            f"T={28.5 + random.gauss(0, 0.05):.2f}", f"P={pres:.2f}", f"ALT={alt:.2f}",
            f"GF={1 if fix else 0}", f"GT={now:%H%M%S}.00",
            f"LAT={lat:.6f}" if fix else "LAT=0", f"LON={lon:.6f}" if fix else "LON=0",
            f"SAT={'08' if fix else 0}", f"HDOP={'1.20' if fix else 0}",
            f"GALT={alt + 61:.1f}" if fix else "GALT=0",
            f"SPD={abs(self.v) * 3.6:.3f}" if fix else "SPD=0",
            f"CRS={self.heading:.2f}" if (fix and moving) else "CRS=0",
        ]
        if cfg.SIM_EXTENDED_FIELDS:
            ra = int(self.t - self.ref_t) if self.ref_state == 1 else -1
            f += [f"C={self.cal_state}", f"RA={ra}", f"TG={self.target_state}", f"ID={self.last_id}",
                  f"DD={self.dist:.1f}", f"OR={self.orient:.1f}" if math.isfinite(self.orient) else "OR=-1",
                  f"SG={self.safety}", f"MA={self.action}"]
        return "|".join(f)


class SimulatorSource(SourceThread):
    """Imita al LoRa de tierra conectado a un rover ATISQUE."""

    _AT_REPLIES = {"AT": "+OK", "AT+ADDRESS?": f"+ADDRESS={cfg.LORA_GROUND_ADDR}",
                   "AT+PARAMETER?": f"+PARAMETER={cfg.LORA_PARAMETER}", "AT+NETWORKID?": "+NETWORKID=18",
                   "AT+BAND?": "+BAND=915000000", "AT+VER?": "+VER=RYLR998 (simulado)"}

    def __init__(self, parent=None):
        super().__init__(parent)
        self._tx: queue.Queue = queue.Queue()

    def send_line(self, line: str) -> bool:
        if not self._running:
            return False
        self._tx.put(line)
        return True

    def run(self):
        rover = self.rover = SimRover()
        self.status.emit("Simulador ATISQUE en marcha (sin hardware)")
        period = cfg.SIM_TELEMETRY_PERIOD_S
        dt = 0.02
        next_tel = 1.0
        replies: list[tuple[float, str]] = []
        t0 = time.perf_counter()
        while self._running:
            # --- comandos desde la interfaz
            while True:
                try:
                    line = self._tx.get_nowait()
                except queue.Empty:
                    break
                replies.append((rover.t + 0.2, self._module_reply(line, rover, next_tel)))
            # --- física
            rover.step(dt)
            for r in [r for r in replies if r[0] <= rover.t]:
                replies.remove(r)
                if r[1]:
                    self.raw_line.emit(r[1])
            if rover.t >= next_tel:
                next_tel += period
                data = rover.telemetry()
                line = f"+RCV=1,{len(data)},{data},{random.randint(-46, -36)},{random.randint(9, 12)}"
                self.raw_line.emit(line)
                self._handle_line(line)
            sleep = t0 + rover.t - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)

    def _module_reply(self, line: str, rover: SimRover, next_tel: float) -> str:
        line = line.strip()
        if line.startswith("AT+SEND="):
            try:
                _dest, length, payload = line[len("AT+SEND="):].split(",", 2)
                if int(length) != len(payload):
                    return "+ERR=5"
            except ValueError:
                return "+ERR=4"
            arrival = rover.t + 0.25
            # half-duplex: si el rover está transmitiendo su telemetría, el paquete se pierde
            lost = cfg.SIM_RADIO_COLLISIONS and next_tel - 0.55 <= arrival <= next_tel + 0.05
            if not lost:
                rover.deliver(payload, arrival)
            return "+OK"
        up = line.upper()
        if up in self._AT_REPLIES:
            return self._AT_REPLIES[up]
        if up.startswith("AT+") and "=" in up:
            return "+OK"
        return "+ERR=4"


# ---------------------------------------------------------------------------
class ReplaySource(SourceThread):
    progress = QtCore.Signal(int, int)

    def __init__(self, path: str, speed: float = 1.0, parent=None):
        super().__init__(parent)
        self.path = path
        self.speed = speed
        self.paused = False

    def run(self):
        try:
            with open(self.path, newline="", encoding="utf-8") as fh:
                rows = list(csv.DictReader(fh))
        except OSError as exc:
            self.status.emit(f"No se pudo abrir la grabación: {exc}")
            return
        if not rows:
            self.status.emit("La grabación está vacía")
            return
        self.status.emit(f"Reproduciendo {os.path.basename(self.path)} ({len(rows)} tramas)")

        prev_pc = None
        for i, row in enumerate(rows):
            if not self._running:
                return
            frame = Frame(**{k: _float(row.get(k)) for k in CSV_COLUMNS})
            if prev_pc is not None and math.isfinite(frame.pc_time):
                wait = max(0.0, min(frame.pc_time - prev_pc, 5.0)) / max(self.speed, 0.01)
                end = time.perf_counter() + wait
                while self._running and (time.perf_counter() < end or self.paused):
                    time.sleep(0.01)
                    if self.paused:
                        end = time.perf_counter() + 0.0
            prev_pc = frame.pc_time
            self.frame_received.emit(frame)
            self.progress.emit(i + 1, len(rows))
        self.status.emit("Reproducción terminada")


def _float(v):
    try:
        return float(v) if v not in (None, "") else math.nan
    except ValueError:
        return math.nan


# ---------------------------------------------------------------------------
class Recorder:
    """Guarda cada trama recibida en un CSV (abrible en Excel / pandas)."""

    def __init__(self, folder: str):
        self.folder = folder
        self._fh = None
        self._writer = None
        self.path = None
        self.count = 0

    @property
    def active(self):
        return self._fh is not None

    def start(self) -> str:
        os.makedirs(self.folder, exist_ok=True)
        name = datetime.now().strftime("grabacion_%Y%m%d_%H%M%S.csv")
        self.path = os.path.join(self.folder, name)
        self._fh = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._fh)
        self._writer.writerow(CSV_COLUMNS)
        self.count = 0
        return self.path

    def write(self, f: Frame):
        if not self._writer:
            return
        self._writer.writerow(["" if (isinstance(v := getattr(f, c), float) and math.isnan(v)) else v
                               for c in CSV_COLUMNS])
        self.count += 1
        if self.count % 20 == 0:
            self._fh.flush()

    def stop(self):
        if self._fh:
            self._fh.close()
        self._fh = None
        self._writer = None
