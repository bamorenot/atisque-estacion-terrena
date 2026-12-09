"""Comandos de la estación terrena hacia el rover ATISQUE (LoRa REYAX RYLR998).

Comandos que entiende el firmware (GPS_Manager.c + freertos.c):

    ATQ|CAL|START|ID=n                       inicia la calibración GPS + giroscopio
    ATQ|CAL|END|ID=n                         la termina y fija la referencia de orientación
    ATQ|TARGET|LAT=x.xxxxxx|LON=y.yyyyyy|ID=n  fija la diana (reemplaza la anterior)
    ATQ|PING                                 sólo incrementa un contador en el rover

n: entero 1..65535 (el firmware no exige que sea único ni creciente).
Se envían con  AT+SEND=<dir rover>,<bytes del mensaje>,<mensaje>  y el módulo responde +OK o +ERR=x.

El firmware NO tiene comando STOP. La parada usa un TARGET inválido ("ATQ|TARGET|STOP"): el rover
borra la diana, la seguridad pasa a 2 y Motor_Manager_Stop() se ejecuta en el siguiente ciclo (≤1 s).

El rover no devuelve confirmación: "+OK" sólo indica que el módulo de tierra transmitió.
Si algún día la telemetría trae el campo ID=, los comandos se marcan como confirmados.
"""
from __future__ import annotations

import csv
import math
import os
import statistics
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime

from pyqtgraph.Qt import QtCore

from . import config as cfg

EARTH_R = 6371000.0

# ----------------------------------------------------------------- tablas del firmware
CAL_STATES = {
    0: ("En espera", "#94a3b8"),
    1: ("START aceptado · calibrando", "#22d3ee"),
    2: ("Calibración correcta", "#22c55e"),
    3: ("Error: GPS no apto (6 muestras estables ≤5 m)", "#f43f5e"),
    4: ("Error: END sin START", "#f43f5e"),
    5: ("Error: distancia (0.5–50 m) o tiempo (5–120 s)", "#f43f5e"),
    6: ("Error: giroscopio sin calibrar", "#f43f5e"),
    7: ("Error: comando o ID inválido", "#f43f5e"),
    8: ("Error: giró más de 45° en el recorrido", "#f43f5e"),
}
SAFETY_STATES = {
    0: ("Autorizado · navegando", "#22c55e"),
    1: ("GPS inválido o antiguo", "#f43f5e"),
    2: ("Sin diana (TARGET)", "#facc15"),
    3: ("Referencia vencida / sin calibrar", "#facc15"),
    4: ("Giroscopio sin lecturas", "#f43f5e"),
    5: (f"Llegó a la diana (≤{cfg.TARGET_ARRIVAL_M:g} m)", "#22c55e"),
    6: (f"Diana demasiado lejos (>{cfg.FW_TARGET_MAX_M:g} m)", "#f43f5e"),
    7: ("Estado o acción SARSA inválidos", "#f43f5e"),
}
MOTOR_ACTIONS = {0: "↑ Avanzar", 1: "↓ Retroceder", 2: "↰ Izquierda", 3: "↱ Derecha", 255: "■ Detenido"}
MISSION_STATES = {0: "IDLE", 1: "ARMED", 2: "FALLING", 3: "TRIGGERED", 4: "FINISHED"}

PAYLOAD_STOP = "ATQ|TARGET|STOP"
PAYLOAD_PING = "ATQ|PING"


# ----------------------------------------------------------------- geometría
def offset_position(lat: float, lon: float, dist_m: float, bearing_deg: float) -> tuple[float, float]:
    """Punto a dist_m metros con rumbo bearing_deg (0 = norte, 90 = este)."""
    b = math.radians(bearing_deg)
    dn, de = dist_m * math.cos(b), dist_m * math.sin(b)
    lat2 = lat + math.degrees(dn / EARTH_R)
    lon2 = lon + math.degrees(de / (EARTH_R * math.cos(math.radians(lat))))
    return lat2, lon2


def distance_bearing(lat1, lon1, lat2, lon2) -> tuple[float, float]:
    """Distancia [m] y rumbo [°, 0 = norte] de 1 a 2 (misma aproximación que el firmware)."""
    lat_m = math.radians((lat1 + lat2) / 2)
    n = math.radians(lat2 - lat1) * EARTH_R
    e = math.radians(lon2 - lon1) * EARTH_R * math.cos(lat_m)
    return math.hypot(e, n), math.degrees(math.atan2(e, n)) % 360.0


# ----------------------------------------------------------------- mensajes
def payload_cal(kind: str, cmd_id: int) -> str:
    return f"ATQ|CAL|{kind}|ID={cmd_id}"


def payload_target(lat: float, lon: float, cmd_id: int) -> str:
    return f"ATQ|TARGET|LAT={lat:.6f}|LON={lon:.6f}|ID={cmd_id}"


def at_send(payload: str, dest: int = cfg.LORA_ROVER_ADDR) -> str:
    """'AT+SEND=1,<bytes>,<payload>' con el largo calculado."""
    return f"AT+SEND={dest},{len(payload.encode('ascii'))},{payload}"


def check_payload(payload: str) -> str | None:
    """Devuelve un mensaje de error o None si el payload es válido."""
    if not payload:
        return "El mensaje está vacío."
    try:
        payload.encode("ascii")
    except UnicodeEncodeError:
        return "Sólo se admiten caracteres ASCII (sin tildes ni ñ)."
    if len(payload) > cfg.LORA_MAX_PAYLOAD:
        return f"El mensaje tiene {len(payload)} bytes; el máximo del RYLR998 es {cfg.LORA_MAX_PAYLOAD}."
    if "," in payload:
        return "El firmware corta el mensaje en la primera coma: no use comas."
    return None


# ----------------------------------------------------------------- cola de envío
@dataclass
class Command:
    seq: int
    kind: str                  # 'CAL START', 'CAL END', 'TARGET', 'STOP', 'PING', 'ATQ', 'AT'
    line: str                  # línea completa que se escribe en el puerto (sin \r\n)
    cmd_id: int | None = None
    meta: dict = field(default_factory=dict)
    t_queued: float = field(default_factory=time.monotonic)
    wall_queued: float = field(default_factory=time.time)
    t_sent: float | None = None
    reply: str = ""
    status: str = "En cola"     # En cola · Enviando · Enviado · Error módulo · Sin respuesta · Confirmado · Cancelado
    wait_new_rcv: bool = False  # esperar un paquete del rover posterior a t_queued
    t_done: float | None = None

    @property
    def is_send(self) -> bool:
        return self.line.startswith("AT+SEND=")

    @property
    def done(self) -> bool:
        return self.status not in ("En cola", "Enviando")


class CommandLink(QtCore.QObject):
    """Serializa los comandos hacia el LoRa de tierra y sigue la calibración y la diana."""

    changed = QtCore.Signal()          # cambió la lista de comandos o el estado de la misión
    tx_line = QtCore.Signal(str)       # línea escrita en el puerto (para la consola)
    message = QtCore.Signal(str)       # avisos para la barra de estado

    def __init__(self, log_dir: str, parent=None):
        super().__init__(parent)
        self.log_dir = log_dir
        self.source = None
        self.commands: list[Command] = []
        self._seq = 0
        self._id = 0
        self._inflight: Command | None = None
        self._rcv_times: deque = deque(maxlen=12)
        self.last_rcv: float | None = None
        self._log_path = None
        self.reset_mission()
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._pump)
        self._timer.start(50)

    # ------------------------------------------------------------ conexión
    def attach(self, source):
        self.source = source if hasattr(source, "send_line") else None
        self._rcv_times.clear()
        self.last_rcv = None
        self._inflight = None
        for c in self.commands:
            if not c.done:
                c.status = "Cancelado"
        self._log_path = None
        self.reset_mission()
        self.changed.emit()

    def detach(self):
        self.attach(None)

    @property
    def connected(self) -> bool:
        return self.source is not None

    def reset_mission(self):
        # calibración (estimada en la estación con los tiempos de envío y el GPS)
        self.cal_phase = "idle"        # idle · calibrando · ref · vencida
        self.cal_t_start = None
        self.cal_start_pos = None
        self.cal_t_end = None
        self.cal_end_pos = None
        self.cal_dist = math.nan
        self.cal_bearing = math.nan
        # diana
        self.target = None             # (lat, lon, id)
        self.stopped_at = None

    # ------------------------------------------------------------ API de envío
    def next_id(self) -> int:
        self._id = self._id % 65535 + 1
        return self._id

    def peek_id(self) -> int:
        return self._id % 65535 + 1

    def send_payload(self, kind: str, payload: str, cmd_id=None, meta=None, wait_new_rcv=False):
        err = check_payload(payload)
        if err:
            self.message.emit(err)
            return None
        return self._queue(Command(self._next_seq(), kind, at_send(payload), cmd_id, meta or {},
                                   wait_new_rcv=wait_new_rcv))

    def send_raw(self, line: str):
        line = line.strip()
        if not line:
            return None
        return self._queue(Command(self._next_seq(), "AT", line))

    def cal_start(self, pos):
        i = self.next_id()
        return self.send_payload("CAL START", payload_cal("START", i), i, {"pos": pos})

    def cal_end(self, pos):
        i = self.next_id()
        return self.send_payload("CAL END", payload_cal("END", i), i, {"pos": pos})

    def send_target(self, lat, lon):
        i = self.next_id()
        return self.send_payload("TARGET", payload_target(lat, lon, i), i, {"lat": lat, "lon": lon})

    def stop(self):
        """Parada: TARGET inválido, enviado dos veces en ventanas distintas por si se pierde uno."""
        # cancelar lo que esté en cola (no queremos mandar una diana después del STOP)
        for c in self.commands:
            if c.status == "En cola":
                c.status = "Cancelado"
        a = self.send_payload("STOP", PAYLOAD_STOP)
        b = self.send_payload("STOP", PAYLOAD_STOP, wait_new_rcv=True)
        return a, b

    def ping(self):
        return self.send_payload("PING", PAYLOAD_PING)

    def pending(self) -> int:
        return sum(1 for c in self.commands if not c.done)

    def _next_seq(self):
        self._seq += 1
        return self._seq

    def _queue(self, cmd: Command):
        if not self.connected:
            self.message.emit("No hay conexión: conecte el LoRa (o el simulador) antes de enviar comandos.")
            return None
        # Pulsar varias veces el mismo botón no debe alargar la cola: el nuevo reemplaza al viejo.
        if cmd.kind in ("CAL START", "CAL END", "TARGET", "PING"):
            for old in self.commands:
                if old.kind == cmd.kind and old.status == "En cola":
                    old.status = "Reemplazado"
                    self._write_log(old)
        self.commands.append(cmd)
        if len(self.commands) > 300:
            self.commands = self.commands[-300:]
        self.changed.emit()
        self._pump()
        return cmd

    # ------------------------------------------------------------ recepción
    def on_raw_line(self, line: str):
        s = line.strip()
        if s.startswith("+RCV="):
            now = time.monotonic()
            self._rcv_times.append(now)
            self.last_rcv = now
            return
        c = self._inflight
        if c is None:
            return
        if c.is_send:
            if s.startswith("+OK") or s.startswith("+ERR"):
                self._resolve(c, s)
        elif s.startswith("+") and not s.startswith("+READY"):
            self._resolve(c, s)

    def on_frame(self, frame):
        """Si la telemetría trae ID= (firmware extendido) se confirman los comandos."""
        lid = getattr(frame, "last_id", math.nan)
        if isinstance(lid, float) and math.isfinite(lid):
            hit = False
            for c in self.commands:
                if c.cmd_id == int(lid) and c.status in ("Enviado", "Sin respuesta"):
                    c.status = "Confirmado"
                    self._write_log(c)
                    hit = True
            if hit:
                self.changed.emit()

    def telemetry_period(self) -> float:
        """Periodo del rover. Los paquetes perdidos dan huecos de 2×, 3×… el periodo:
        se dividen por ese múltiplo para no sobrestimarlo."""
        if len(self._rcv_times) < 3:
            return cfg.TELEMETRY_PERIOD_S
        t = list(self._rcv_times)
        nom = cfg.TELEMETRY_PERIOD_S
        gaps = []
        for a, b in zip(t[:-1], t[1:]):
            g = b - a
            k = max(1, round(g / nom))
            if g > 0.3 * nom and abs(g / k - nom) < 0.35 * nom:
                gaps.append(g / k)
        return statistics.median(gaps) if gaps else nom

    # ------------------------------------------------------------ motor de envío
    def _window_ok(self, c: Command, now: float) -> bool:
        if not c.is_send:
            return True                                   # comandos al módulo: sin ventana
        period = self.telemetry_period()
        waited = now - c.t_queued
        if self.last_rcv is None or now - self.last_rcv > 4 * period:
            return True                                   # no hay telemetría: no se puede sincronizar
        if c.wait_new_rcv and self.last_rcv <= c.t_queued and waited < period + 1.0:
            return False                                  # 2.ª copia del STOP: en otro ciclo
        # fase dentro del ciclo del rover (vale aunque se hayan perdido paquetes)
        phase = (now - self.last_rcv) % period
        busy_from = period - cfg.ROVER_AIRTIME_S - cfg.TX_GUARD_S
        if 0.08 <= phase <= busy_from:
            return True                                   # el rover está escuchando: enviar ya
        return waited > cfg.TX_MAX_WAIT_S                 # no retener más de TX_MAX_WAIT_S

    def _pump(self):
        now = time.monotonic()
        c = self._inflight
        if c is not None:
            if now - c.t_sent > self._reply_timeout(c):
                self._resolve(c, "")
            return
        if self.source is None:
            return
        for c in self.commands:
            if c.status != "En cola":
                continue
            if not self._window_ok(c, now):
                return
            if not self.source.send_line(c.line):
                c.status = "Error"
                c.reply = "puerto cerrado"
                self.changed.emit()
                return
            c.status = "Enviando"
            c.t_sent = now
            self._inflight = c
            self.tx_line.emit(c.line)
            self.changed.emit()
            return

    @staticmethod
    def _reply_timeout(c: Command) -> float:
        # +OK llega cuando el paquete terminó de salir (≈ 0,1–0,2 s); 1,2 s sobra.
        return 1.2 if c.is_send else cfg.MODULE_REPLY_TIMEOUT_S

    def _resolve(self, c: Command, reply: str):
        self._inflight = None
        c.t_done = time.monotonic()
        c.reply = reply
        if not reply:
            c.status = "Sin respuesta"
        elif reply.startswith("+ERR"):
            c.status = "Error módulo"
        else:
            c.status = "Enviado" if c.is_send else "OK"
        if c.status in ("Enviado", "Sin respuesta") and c.is_send:
            self._apply(c)
        if c.status == "Error módulo":
            self.message.emit(f"El módulo LoRa respondió {reply} a: {c.line}")
        self._write_log(c)
        self.changed.emit()

    def _apply(self, c: Command):
        """Actualiza el modelo de misión de la estación (el rover no confirma)."""
        t = c.t_sent
        if c.kind == "CAL START":
            self.cal_phase = "calibrando"
            self.cal_t_start = t
            self.cal_start_pos = c.meta.get("pos")
            self.cal_t_end = None
            self.cal_end_pos = None
            self.cal_dist = self.cal_bearing = math.nan
        elif c.kind == "CAL END":
            if self.cal_phase == "calibrando":
                self.cal_t_end = t
                self.cal_end_pos = c.meta.get("pos")
                if self.cal_start_pos and self.cal_end_pos:
                    self.cal_dist, self.cal_bearing = distance_bearing(*self.cal_start_pos, *self.cal_end_pos)
                ok_time = cfg.CAL_MIN_S <= t - self.cal_t_start <= cfg.CAL_MAX_S
                ok_dist = (not math.isfinite(self.cal_dist)
                           or cfg.CAL_MIN_DIST_M <= self.cal_dist <= cfg.CAL_MAX_DIST_M)
                self.cal_phase = "ref" if (ok_time and ok_dist) else "fallida"
            else:
                self.cal_phase = "fallida"
        elif c.kind == "TARGET":
            self.target = (c.meta["lat"], c.meta["lon"], c.cmd_id)
            self.stopped_at = None
        elif c.kind == "STOP":
            self.target = None
            self.stopped_at = t

    # ------------------------------------------------------------ estado estimado
    def cal_elapsed(self) -> float:
        if self.cal_phase != "calibrando" or self.cal_t_start is None:
            return math.nan
        return time.monotonic() - self.cal_t_start

    def ref_remaining(self) -> float:
        if self.cal_phase != "ref" or self.cal_t_end is None:
            return math.nan
        r = cfg.REF_VALID_S - (time.monotonic() - self.cal_t_end)
        if r <= 0:
            self.cal_phase = "vencida"
            return math.nan
        return r

    # ------------------------------------------------------------ registro CSV
    def _ensure_log(self):
        if self._log_path is None:
            os.makedirs(self.log_dir, exist_ok=True)
            self._log_path = os.path.join(self.log_dir, datetime.now().strftime("comandos_%Y%m%d_%H%M%S.csv"))
            with open(self._log_path, "w", newline="", encoding="utf-8") as fh:
                csv.writer(fh).writerow(["hora", "tipo", "id", "linea", "respuesta_modulo", "estado",
                                         "espera_cola_s", "respuesta_modulo_s"])
        return self._log_path

    def _write_log(self, c: Command):
        try:
            with open(self._ensure_log(), "a", newline="", encoding="utf-8") as fh:
                csv.writer(fh).writerow([datetime.fromtimestamp(c.wall_queued).strftime("%H:%M:%S"),
                                         c.kind, c.cmd_id or "", c.line, c.reply, c.status,
                                         f"{c.t_sent - c.t_queued:.2f}" if c.t_sent else "",
                                         f"{c.t_done - c.t_sent:.2f}" if c.t_sent and c.t_done else ""])
        except OSError:
            pass

    @property
    def log_path(self):
        return self._log_path
