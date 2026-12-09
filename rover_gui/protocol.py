"""Formato de la trama de telemetría que llega por el LoRa (puerto serial TTL).

Trama propuesta (una línea de texto ASCII terminada en '\\n'):

    $R,t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,temp,pres,lat,lon*CK

    t_ms        milisegundos desde que arrancó el rover (millis())
    ax,ay,az    acelerómetro  [g]
    gx,gy,gz    giroscopio    [°/s]
    mx,my,mz    magnetómetro  [µT]
    temp        temperatura BMP280 [°C]
    pres        presión BMP280     [hPa]
    lat,lon     GPS en grados decimales (0,0 = sin fix)
    *CK         OPCIONAL: checksum XOR (estilo NMEA) en hexadecimal de todo lo que
                hay entre '$' y '*'. Si viene, se verifica; si no viene, se acepta.

Ejemplo:
    $R,123456,0.012,-0.020,0.998,0.51,-0.12,0.03,23.1,-4.2,40.8,24.50,752.31,4.638200,-74.084000*49

También se aceptan las líneas de módulos LoRa con comandos AT tipo REYAX (RYLR896/998):
    +RCV=<dir>,<largo>,<trama>,<rssi>,<snr>
de las que además se extraen RSSI y SNR.

FORMATO REAL DEL ROVER (dic 2026): pares CLAVE=valor separados por '|', dentro de +RCV:

    +RCV=1,165,CS|ST=1|AX=-0.09|AY=-0.08|AZ=1.08|GX=-1.24|GY=3.69|GZ=3.18|T=25.28|P=825.45|
         ALT=1695.98|GF=1|GT=234056.00|LAT=2.446095|LON=-76.598479|SAT=0|HDOP=0|GALT=0|SPD=0|CRS=0,-28,12

    CS          cabecera de la trama
    AX..GZ      acelerómetro [g] y giroscopio [°/s]
    T, P, ALT   temperatura [°C], presión [hPa] y altitud barométrica [m] (BMP280)
    GF          fix del GPS (1 = válido)
    GT          hora UTC del GPS (hhmmss.cc)
    LAT, LON    posición [grados]
    SAT, HDOP   satélites y HDOP
    GALT        altitud GPS [m]
    SPD, CRS    velocidad [km/h] y rumbo [°] del GPS (sentencia VTG)
    ST          estado de misión del CanSat (Mission_Manager.h), no del rover
No trae magnetómetro ni millis(): la orientación se calcula sin brújula y el tiempo es el del PC.
Las claves desconocidas se ignoran y las que falten quedan en NaN.

Si cambian el formato, sólo hay que tocar este archivo.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields

HEADER = "$R"
FIELDS = ["t_ms", "ax", "ay", "az", "gx", "gy", "gz",
          "mx", "my", "mz", "temp", "pres", "lat", "lon"]


class ParseError(ValueError):
    pass


@dataclass
class Frame:
    t_ms: float = math.nan
    ax: float = math.nan
    ay: float = math.nan
    az: float = math.nan
    gx: float = math.nan
    gy: float = math.nan
    gz: float = math.nan
    mx: float = math.nan
    my: float = math.nan
    mz: float = math.nan
    temp: float = math.nan
    pres: float = math.nan
    lat: float = math.nan
    lon: float = math.nan
    rssi: float = math.nan
    snr: float = math.nan
    # --- campos extra de la trama CLAVE=valor
    status: float = math.nan     # ST
    alt_baro: float = math.nan   # ALT calculada en el rover [m]
    gps_fix: float = math.nan    # GF
    gps_time: float = math.nan   # GT hhmmss.cc (UTC)
    sats: float = math.nan       # SAT
    hdop: float = math.nan       # HDOP
    gps_alt: float = math.nan    # GALT [m]
    gps_speed: float = math.nan  # SPD
    gps_course: float = math.nan # CRS [°]
    # --- campos opcionales (el firmware actual NO los envía; se usan si aparecen)
    cal_state: float = math.nan     # C   dbg_cal_estado
    ref_age: float = math.nan       # RA  s desde dbg_ref_orientacion_tick_ms
    target_state: float = math.nan  # TG  dbg_target_estado
    last_id: float = math.nan       # ID  último ID de comando aceptado
    target_dist: float = math.nan   # DD  dbg_diana_distancia_m
    fw_heading: float = math.nan    # OR  dbg_orientacion_rover_deg
    safety: float = math.nan        # SG  dbg_seguridad_motor_estado
    motor_action: float = math.nan  # MA  dbg_motor_accion
    pc_time: float = math.nan   # hora del PC al recibir (time.time())

    @property
    def gps_valid(self) -> bool:
        if self.gps_fix == 0:
            return False
        return (math.isfinite(self.lat) and math.isfinite(self.lon)
                and not (abs(self.lat) < 1e-7 and abs(self.lon) < 1e-7))

    @property
    def mag_valid(self) -> bool:
        vals = (self.mx, self.my, self.mz)
        return all(math.isfinite(v) for v in vals) and any(v != 0 for v in vals)


CSV_COLUMNS = [f.name for f in fields(Frame)]


def checksum(payload: str) -> str:
    c = 0
    for ch in payload:
        c ^= ord(ch)
    return f"{c:02X}"


def _to_float(text: str) -> float:
    text = text.strip()
    if not text:
        return math.nan
    return float(text)


def _parse_reyax(line: str) -> tuple[str, float, float]:
    """'+RCV=addr,len,data,rssi,snr' -> (data, rssi, snr)."""
    body = line[len("+RCV="):]
    parts = body.split(",", 2)
    if len(parts) < 3:
        raise ParseError("línea +RCV incompleta")
    try:
        length = int(parts[1])
    except ValueError as exc:
        raise ParseError("largo inválido en +RCV") from exc
    rest = parts[2]
    if len(rest) < length:
        raise ParseError(f"paquete +RCV truncado ({len(rest)} de {length} caracteres)")
    data = rest[:length]
    tail = rest[length + 1:].split(",")
    rssi = _to_float(tail[0]) if len(tail) > 0 and tail[0] else math.nan
    snr = _to_float(tail[1]) if len(tail) > 1 and tail[1] else math.nan
    return data, rssi, snr


KV_KEYS = {
    "AX": "ax", "AY": "ay", "AZ": "az",
    "GX": "gx", "GY": "gy", "GZ": "gz",
    "MX": "mx", "MY": "my", "MZ": "mz",
    "T": "temp", "P": "pres", "ALT": "alt_baro",
    "ST": "status", "GF": "gps_fix", "GT": "gps_time",
    "LAT": "lat", "LON": "lon", "SAT": "sats", "HDOP": "hdop",
    "GALT": "gps_alt", "SPD": "gps_speed", "CRS": "gps_course",
    "MS": "t_ms",
    # opcionales (ver Frame)
    "C": "cal_state", "CAL": "cal_state", "RA": "ref_age", "TG": "target_state",
    "ID": "last_id", "DD": "target_dist", "OR": "fw_heading", "SG": "safety",
    "MA": "motor_action",
}
KV_REQUIRED = ("ax", "ay", "az", "gx", "gy", "gz")


def _parse_kv(data: str) -> dict:
    """'CS|ST=1|AX=-0.09|...' -> {'status': 1.0, 'ax': -0.09, ...}"""
    values = {}
    for token in data.split("|"):
        if "=" not in token:
            continue                      # cabecera ('CS') u otro texto
        key, _, val = token.partition("=")
        name = KV_KEYS.get(key.strip().upper())
        if name is None:
            continue
        try:
            values[name] = _to_float(val)
        except ValueError as exc:
            raise ParseError(f"valor no numérico en {key}: {val!r}") from exc
    missing = [k for k in KV_REQUIRED if k not in values]
    if missing:
        raise ParseError(f"faltan campos: {', '.join(missing)}")
    return values


def parse_line(line: str) -> Frame | None:
    """Convierte una línea en Frame.

    Devuelve None si la línea no es telemetría (por ejemplo mensajes de depuración).
    Lanza ParseError si parece telemetría pero está corrupta.
    """
    line = line.strip().strip("\x00")
    if not line:
        return None

    rssi = snr = math.nan
    if line.startswith("+RCV="):
        line, rssi, snr = _parse_reyax(line)

    if "|" in line and "=" in line:      # formato real CLAVE=valor
        return Frame(**_parse_kv(line), rssi=rssi, snr=snr)

    start = line.find(HEADER + ",")
    if start < 0:
        return None
    line = line[start:]

    if "*" in line:
        payload, ck = line[1:].split("*", 1)
        ck = ck.strip()[:2].upper()
        if ck and checksum(payload) != ck:
            raise ParseError(f"checksum incorrecto ({ck} != {checksum(payload)})")
    else:
        payload = line[1:]

    parts = payload.split(",")[1:]   # quitar 'R'
    if len(parts) != len(FIELDS):
        raise ParseError(f"se esperaban {len(FIELDS)} campos y llegaron {len(parts)}")
    try:
        values = {name: _to_float(p) for name, p in zip(FIELDS, parts)}
    except ValueError as exc:
        raise ParseError(f"valor no numérico: {exc}") from exc

    return Frame(**values, rssi=rssi, snr=snr)


def build_line(f: Frame, with_checksum: bool = True) -> str:
    """Genera una trama de texto (la usa el simulador; sirve de referencia para el firmware)."""
    vals = [
        f"{f.t_ms:.0f}",
        f"{f.ax:.3f}", f"{f.ay:.3f}", f"{f.az:.3f}",
        f"{f.gx:.2f}", f"{f.gy:.2f}", f"{f.gz:.2f}",
        f"{f.mx:.1f}", f"{f.my:.1f}", f"{f.mz:.1f}",
        f"{f.temp:.2f}", f"{f.pres:.2f}",
        f"{f.lat:.6f}", f"{f.lon:.6f}",
    ]
    payload = "R," + ",".join(vals)
    if with_checksum:
        return f"${payload}*{checksum(payload)}"
    return f"${payload}"
