"""Panel de misión ATISQUE (calibración, diana, parada) y consola LoRa."""
from __future__ import annotations

import math
import time
from datetime import datetime

from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from . import config as cfg
from .commands import (CAL_STATES, MISSION_STATES, MOTOR_ACTIONS, PAYLOAD_PING, SAFETY_STATES,
                       at_send, check_payload, distance_bearing, offset_position, payload_target)
from .widgets import Card, fmt

GREEN, RED, YELLOW, GREY, CYAN, VIOLET = "#22c55e", "#f43f5e", "#facc15", "#64748b", "#22d3ee", "#a78bfa"

PANEL_STYLE = """
QGroupBox { background:#111830; border:1px solid #1e293b; border-radius:12px; margin-top:14px;
            padding:12px 10px 10px 10px; font-weight:700; }
QGroupBox::title { subcontrol-origin: margin; left:12px; padding:0 4px; color:#22d3ee;
                   letter-spacing:1px; font-size:9pt; }
QDoubleSpinBox, QSpinBox, QLineEdit { background:#0b1020; border:1px solid #273449; border-radius:6px;
            padding:4px 6px; font-family:'Consolas'; }
QDoubleSpinBox:focus, QSpinBox:focus, QLineEdit:focus { border-color:#22d3ee; }
QPushButton#stop { background:#e11d48; color:white; font-weight:800; font-size:12pt; border:none;
                   border-radius:9px; padding:10px; letter-spacing:1px; }
QPushButton#stop:hover { background:#f43f5e; }
QPushButton#stop:disabled { background:#3b1622; color:#94a3b8; }
QPushButton#go { background:#0e7490; color:white; font-weight:700; border:none; }
QPushButton#go:hover { background:#0891b2; }
QPushButton#go:disabled { background:#16203a; color:#475569; }
QLabel#mono { font-family:'Consolas'; font-size:9pt; color:#cbd5e1; background:#0b1020;
              border:1px solid #1e293b; border-radius:6px; padding:5px; }
QLabel#hintBox { color:#cbd5e1; background:#0b1020; border-left:3px solid #22d3ee; padding:6px 8px;
                 font-size:9pt; }
QLabel#chk { font-size:9pt; }
QTreeWidget { background:#0b1020; border:1px solid #1e293b; border-radius:6px; font-size:9pt; }
QHeaderView::section { background:#16203a; color:#94a3b8; border:none; padding:3px; }
QPlainTextEdit { background:#070b16; border:1px solid #1e293b; border-radius:8px;
                 font-family:'Consolas'; font-size:9pt; }
QCheckBox { font-size:9pt; color:#94a3b8; }
"""


def _dot(ok: bool | None) -> str:
    if ok is None:
        return f"<span style='color:{GREY}'>●</span>"
    return f"<span style='color:{GREEN if ok else RED}'>●</span>"


def _finite(v) -> bool:
    return isinstance(v, (int, float)) and math.isfinite(v)


class MissionPanel(QtWidgets.QScrollArea):
    pick_toggled = QtCore.Signal(bool)

    def __init__(self, link, state, parent=None):
        super().__init__(parent)
        self.link, self.state = link, state
        self.setWidgetResizable(True)
        self.setMinimumWidth(470)
        self.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setStyleSheet(PANEL_STYLE)
        w = QtWidgets.QWidget()
        self.setWidget(w)
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(8, 0, 6, 8)
        lay.setSpacing(8)

        # ---------------- parada
        self.btn_stop = QtWidgets.QPushButton("■  DETENER ROVER", objectName="stop")
        self.btn_stop.setToolTip("Envía 'ATQ|TARGET|STOP' (dos veces). El firmware no tiene comando STOP:\n"
                                 "un TARGET inválido borra la diana y los motores se detienen en ≤1 s.")
        self.btn_stop.clicked.connect(self._stop)
        lay.addWidget(self.btn_stop)

        # ---------------- estado
        self.card = Card("Estado del rover ATISQUE", [
            ("radio", "Radio", ""), ("cal", "Calibración", ""), ("ref", "Referencia", ""),
            ("tgt", "Diana", ""), ("seg", "Seguridad", ""), ("act", "Motores", ""),
            ("hdg", "Rumbo", ""), ("st", "Misión CanSat (ST)", "")], VIOLET)
        for lbl in self.card.values.values():
            lbl.setWordWrap(True)
            lbl.setStyleSheet("")
            lbl.setMinimumWidth(10)
            lbl.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        lay.addWidget(self.card)
        self.ext_note = QtWidgets.QLabel(objectName="hint")
        self.ext_note.setWordWrap(True)
        self.ext_note.setText("Valores en gris = estimados por la estación. El firmware actual no "
                              "reporta calibración, seguridad ni motores por LoRa.")
        lay.addWidget(self.ext_note)

        lay.addWidget(self._build_cal())
        lay.addWidget(self._build_target())
        lay.addWidget(self._build_log())
        lay.addStretch(1)
        self.set_enabled(False)

    # ================================================================== construcción
    def _build_cal(self):
        g = QtWidgets.QGroupBox("1 · CALIBRACIÓN (GPS + GIROSCOPIO)")
        v = QtWidgets.QVBoxLayout(g)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(14)
        self.chk = {}
        for i, (k, txt) in enumerate((("fix", "GPS con fix"), ("sat", "Satélites ≥ 5"),
                                      ("hdop", "HDOP ≤ 2.5"), ("still", f"Quieto ≥ {cfg.CAL_STILL_S:.0f} s"))):
            lbl = QtWidgets.QLabel(objectName="chk")
            grid.addWidget(lbl, i // 2, i % 2)
            self.chk[k] = (lbl, txt)
        v.addLayout(grid)

        row = QtWidgets.QHBoxLayout()
        self.btn_cal_start = QtWidgets.QPushButton("▶  CAL START", objectName="go")
        self.btn_cal_end = QtWidgets.QPushButton("■  CAL END", objectName="go")
        self.btn_cal_start.clicked.connect(self._cal_start)
        self.btn_cal_end.clicked.connect(self._cal_end)
        row.addWidget(self.btn_cal_start)
        row.addWidget(self.btn_cal_end)
        v.addLayout(row)

        self.cal_info = QtWidgets.QLabel(objectName="mono")
        self.cal_info.setTextFormat(QtCore.Qt.TextFormat.RichText)
        v.addWidget(self.cal_info)
        self.ref_bar = QtWidgets.QProgressBar()
        self.ref_bar.setRange(0, int(cfg.REF_VALID_S))
        self.ref_bar.setFormat("Referencia: %v s")
        v.addWidget(self.ref_bar)
        self.cal_hint = QtWidgets.QLabel(objectName="hintBox")
        self.cal_hint.setWordWrap(True)
        v.addWidget(self.cal_hint)
        return g

    def _build_target(self):
        g = QtWidgets.QGroupBox("2 · DIANA (TARGET)")
        v = QtWidgets.QVBoxLayout(g)

        rel = QtWidgets.QHBoxLayout()
        rel.addWidget(QtWidgets.QLabel("A"))
        self.sp_dist = QtWidgets.QDoubleSpinBox(decimals=1, minimum=1, maximum=cfg.TARGET_MAX_M, suffix=" m",
                                                value=cfg.TARGET_DEFAULT_M)
        rel.addWidget(self.sp_dist)
        rel.addWidget(QtWidgets.QLabel("rumbo"))
        self.sp_brg = QtWidgets.QDoubleSpinBox(decimals=0, minimum=0, maximum=359, suffix=" °", wrapping=True)
        self.sp_brg.setToolTip("0 = Norte, 90 = Este, 180 = Sur, 270 = Oeste")
        rel.addWidget(self.sp_brg)
        self.btn_from_pos = QtWidgets.QPushButton("Calcular")
        self.btn_from_pos.setToolTip("Calcula la diana desde la última posición GPS del rover")
        self.btn_from_pos.clicked.connect(self._target_from_pos)
        rel.addWidget(self.btn_from_pos)
        rel.addStretch(1)
        lbl = QtWidgets.QLabel("Desde la posición del rover:", objectName="hint")
        v.addWidget(lbl)
        v.addLayout(rel)

        f = QtWidgets.QGridLayout()
        f.addWidget(QtWidgets.QLabel("Latitud"), 0, 0)
        f.addWidget(QtWidgets.QLabel("Longitud"), 0, 1)
        self.sp_lat = QtWidgets.QDoubleSpinBox(decimals=6, minimum=-90, maximum=90, singleStep=0.00001)
        self.sp_lon = QtWidgets.QDoubleSpinBox(decimals=6, minimum=-180, maximum=180, singleStep=0.00001)
        for sp in (self.sp_lat, self.sp_lon, self.sp_dist, self.sp_brg):
            sp.setLocale(QtCore.QLocale.c())          # punto decimal, como en el GPS
        for sp in (self.sp_lat, self.sp_lon):
            sp.valueChanged.connect(self._preview)
        f.addWidget(self.sp_lat, 1, 0)
        f.addWidget(self.sp_lon, 1, 1)
        v.addLayout(f)

        row = QtWidgets.QHBoxLayout()
        self.btn_pick = QtWidgets.QPushButton("⌖ Elegir en el mapa")
        self.btn_pick.setCheckable(True)
        self.btn_pick.setToolTip("Activa y haga clic en el mapa de trayectoria para poner la diana")
        self.btn_pick.toggled.connect(self.pick_toggled.emit)
        self.btn_send_tgt = QtWidgets.QPushButton("➤  Enviar TARGET", objectName="go")
        self.btn_send_tgt.clicked.connect(self._send_target)
        row.addWidget(self.btn_pick)
        row.addWidget(self.btn_send_tgt, 1)
        v.addLayout(row)

        self.tgt_info = QtWidgets.QLabel()
        self.tgt_info.setWordWrap(True)
        v.addWidget(self.tgt_info)
        self.tgt_preview = QtWidgets.QLabel(objectName="mono")
        self.tgt_preview.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        self.tgt_preview.setWordWrap(True)
        v.addWidget(self.tgt_preview)
        self._tgt_set = False
        return g

    def _build_log(self):
        g = QtWidgets.QGroupBox("COMANDOS ENVIADOS")
        v = QtWidgets.QVBoxLayout(g)
        self.tree = QtWidgets.QTreeWidget()
        self.tree.setHeaderLabels(["Hora", "Comando", "ID", "Estado"])
        self.tree.setRootIsDecorated(False)
        self.tree.setMinimumHeight(150)
        hdr = self.tree.header()
        hdr.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.Stretch)
        hdr.setSectionResizeMode(2, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(3, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        v.addWidget(self.tree)
        note = QtWidgets.QLabel("«Enviado» = el LoRa de tierra respondió +OK. El rover no confirma: "
                                "verifique con el LED LD3 (START fijo · END ok 3 parpadeos · error 5 · "
                                "TARGET ok 1 · inválido 2).", objectName="hint")
        note.setWordWrap(True)
        v.addWidget(note)
        return g

    # ================================================================== acciones
    def set_enabled(self, on: bool):
        for w in (self.btn_stop, self.btn_cal_start, self.btn_cal_end, self.btn_send_tgt):
            w.setEnabled(on)

    def _confirm(self, title, text) -> bool:
        r = QtWidgets.QMessageBox.question(self, title, text,
                                           QtWidgets.QMessageBox.StandardButton.Yes
                                           | QtWidgets.QMessageBox.StandardButton.No,
                                           QtWidgets.QMessageBox.StandardButton.No)
        return r == QtWidgets.QMessageBox.StandardButton.Yes

    def _stop(self):
        self.link.stop()

    def _cal_checks(self):
        f = self.state.last
        fix = bool(f is not None and f.gps_valid and self.state.gps_age() < cfg.LINK_TIMEOUT_S)
        sat = None if f is None or not _finite(f.sats) else f.sats >= 5
        hdop = None if f is None or not _finite(f.hdop) or f.hdop <= 0 else f.hdop <= 2.5
        still = self.state.still_seconds()
        return {"fix": fix, "sat": sat, "hdop": hdop, "still": fix and still >= cfg.CAL_STILL_S}, still

    def _cal_start(self):
        checks, still = self._cal_checks()
        bad = [self.chk[k][1] for k, ok in checks.items() if ok is False]
        if bad and not self._confirm("CAL START", "No se cumple: " + ", ".join(bad) +
                                     ".\n\nEl rover rechazará START (código 3) si no tiene 6 posiciones GPS "
                                     "estables en los últimos 15 s.\n¿Enviar de todas formas?"):
            return
        if self.link.cal_phase == "ref" and not self._confirm(
                "CAL START", "Hay una referencia vigente. START la invalida y el rover se detendrá.\n¿Continuar?"):
            return
        self.link.cal_start(self.state.position())

    def _cal_end(self):
        L = self.link
        if L.cal_phase != "calibrando":
            if not self._confirm("CAL END", "La estación no registró un CAL START enviado.\n"
                                 "Si el rover no está calibrando, END falla (código 4) y anula la referencia."
                                 "\n¿Enviar de todas formas?"):
                return
        else:
            el = L.cal_elapsed()
            _, still = self._cal_checks()
            warn = []
            if el < cfg.CAL_MIN_S:
                warn.append(f"pasaron sólo {el:.0f} s (mínimo {cfg.CAL_MIN_S:.0f} s)")
            if el > cfg.CAL_MAX_S:
                warn.append(f"pasaron {el:.0f} s (máximo {cfg.CAL_MAX_S:.0f} s)")
            if still < cfg.CAL_STILL_S - 2:
                warn.append(f"el rover lleva sólo {still:.0f} s quieto (recomendado {cfg.CAL_STILL_S:.0f} s)")
            if warn and not self._confirm("CAL END", "Atención: " + "; ".join(warn) + ".\n¿Enviar END?"):
                return
        L.cal_end(self.state.position())

    def _target_from_pos(self):
        pos = self.state.position()
        if pos is None:
            QtWidgets.QMessageBox.information(self, "Diana", "Todavía no hay posición GPS del rover.")
            return
        lat, lon = offset_position(*pos, self.sp_dist.value(), self.sp_brg.value())
        self.set_target_input(lat, lon)

    def set_target_input(self, lat, lon):
        self._tgt_set = True
        self.sp_lat.blockSignals(True)
        self.sp_lat.setValue(lat)
        self.sp_lat.blockSignals(False)
        self.sp_lon.setValue(lon)
        self._preview()

    def target_input(self):
        return (self.sp_lat.value(), self.sp_lon.value()) if self._tgt_set else None

    def _send_target(self):
        if not self._tgt_set:
            QtWidgets.QMessageBox.information(self, "Diana", "Defina primero la diana (desde la posición, "
                                              "en el mapa o escribiendo latitud y longitud).")
            return
        lat, lon = self.sp_lat.value(), self.sp_lon.value()
        pos = self.state.position()
        if pos is not None:
            d, _ = distance_bearing(*pos, lat, lon)
            if not (cfg.TARGET_ARRIVAL_M < d <= cfg.TARGET_MAX_M):
                if not self._confirm("TARGET", f"La diana está a {d:.1f} m del rover.\nEl firmware sólo "
                                     f"acepta dianas entre {cfg.TARGET_ARRIVAL_M:g} y {cfg.TARGET_MAX_M:g} m.\n"
                                     "¿Enviar de todas formas?"):
                    return
            elif d > cfg.FW_TARGET_MAX_M:
                if not self._confirm("TARGET", f"La diana está a {d:.0f} m.\nOjo: el firmware actual detiene los "
                                     f"motores si la diana está a más de {cfg.FW_TARGET_MAX_M:.0f} m (seguridad 6) "
                                     f"y la referencia de rumbo dura {cfg.REF_VALID_S:.0f} s.\n¿Enviar de todas formas?"):
                    return
        self.link.send_target(lat, lon)
        self.btn_pick.setChecked(False)

    def _preview(self, *_):
        self._tgt_set = self._tgt_set or (self.sp_lat.value() != 0 or self.sp_lon.value() != 0)
        if not self._tgt_set:
            self.tgt_preview.setText("—")
            return
        p = payload_target(self.sp_lat.value(), self.sp_lon.value(), self.link.peek_id())
        self.tgt_preview.setText(at_send(p))

    # ================================================================== refresco (~10 Hz)
    def refresh(self, stale: bool):
        L, st, f = self.link, self.state, self.state.last
        c = self.card
        has = lambda attr: f is not None and _finite(getattr(f, attr))   # noqa: E731

        # radio
        if not L.connected:
            c.set("radio", "Sin conexión", GREY)
        elif L.pending():
            c.set("radio", f"Enviando… ({L.pending()} en cola)", CYAN)
        else:
            per = L.telemetry_period()
            c.set("radio", f"Lista · paquete cada {per:.1f} s" if not stale else "Sin telemetría reciente",
                  GREEN if not stale else YELLOW)

        # calibración
        if has("cal_state"):
            txt, col = CAL_STATES.get(int(f.cal_state), (f"código {f.cal_state:.0f}", GREY))
            c.set("cal", txt, col)
        else:
            ph = L.cal_phase
            txt = {"idle": ("Sin calibrar", GREY), "calibrando": (f"Calibrando · {L.cal_elapsed():.0f} s", CYAN),
                   "ref": ("Hecha (estimado)", "#86efac"), "vencida": ("Referencia vencida", YELLOW),
                   "fallida": ("Probablemente falló (estimado)", RED)}[ph]
            c.set("cal", *txt)

        # referencia
        rem = math.nan
        if has("ref_age") and f.ref_age >= 0:
            rem = cfg.REF_VALID_S - f.ref_age
            c.set("ref", f"{max(rem, 0):.0f} s restantes" if rem > 0 else "Vencida", GREEN if rem > 15 else YELLOW)
        else:
            rem = L.ref_remaining()
            if _finite(rem):
                c.set("ref", f"≈ {rem:.0f} s restantes (estimado)", "#86efac" if rem > 15 else YELLOW)
            else:
                c.set("ref", "No vigente", GREY)
        self.ref_bar.setValue(int(rem) if _finite(rem) and rem > 0 else 0)

        # diana
        pos = st.position()
        if L.target:
            lat, lon, i = L.target
            if has("target_dist") and f.target_dist >= 0:
                c.set("tgt", f"ID {i} · {f.target_dist:.1f} m (rover)", YELLOW)
            elif pos:
                d, _ = distance_bearing(*pos, lat, lon)
                c.set("tgt", f"ID {i} · {d:.1f} m", YELLOW)
            else:
                c.set("tgt", f"ID {i} enviada", YELLOW)
        elif L.stopped_at:
            c.set("tgt", "Borrada (STOP enviado)", RED)
        else:
            c.set("tgt", "Sin diana", GREY)

        # seguridad / motores
        if has("safety"):
            txt, col = SAFETY_STATES.get(int(f.safety), (f"código {f.safety:.0f}", GREY))
            c.set("seg", f"{int(f.safety)} · {txt}", col)
        else:
            c.set("seg", self._safety_estimate(rem, pos), GREY)
        if has("motor_action"):
            a = int(f.motor_action)
            c.set("act", MOTOR_ACTIONS.get(a, str(a)), GREEN if a in (0, 1, 2, 3) else GREY)
        else:
            c.set("act", "no reportado", GREY)

        # rumbo / ST
        if _finite(st.heading):
            c.set("hdg", f"{st.heading:.0f}° · {st.heading_src}", None)
        else:
            c.set("hdg", "— sin dato", GREY)
        if has("status"):
            c.set("st", f"{int(f.status)} · {MISSION_STATES.get(int(f.status), '?')}",
                  RED if int(f.status) in (2, 3) else None)
        else:
            c.set("st", "—", GREY)

        self._refresh_cal(stale)
        self._refresh_target(pos)
        if L.connected and not self.btn_stop.isEnabled():
            self.set_enabled(True)
        elif not L.connected and self.btn_stop.isEnabled():
            self.set_enabled(False)

    def _safety_estimate(self, rem, pos) -> str:
        L, st = self.link, self.state
        if st.gps_age() > cfg.LINK_TIMEOUT_S:
            return "≈ 1 · sin GPS reciente"
        if not L.target:
            return "≈ 2 · sin diana"
        if not _finite(rem):
            return "≈ 3 · sin referencia vigente"
        d, _ = distance_bearing(*pos, *L.target[:2])
        if d <= cfg.TARGET_ARRIVAL_M:
            return "≈ 5 · llegó"
        if d > cfg.FW_TARGET_MAX_M:
            return "≈ 6 · diana muy lejos"
        return "≈ 0 · debería navegar"

    def _refresh_cal(self, stale):
        L = self.link
        checks, still = self._cal_checks()
        for k, ok in checks.items():
            lbl, txt = self.chk[k]
            extra = f" ({still:.0f} s)" if k == "still" and checks["fix"] else ""
            lbl.setText(f"{_dot(ok)} {txt}{extra}")

        if L.cal_phase == "calibrando":
            el = L.cal_elapsed()
            d = math.nan
            if L.cal_start_pos and self.state.position():
                d, _ = distance_bearing(*L.cal_start_pos, *self.state.position())
            lo, hi = cfg.CAL_REC_DIST_M
            dcol = GREEN if _finite(d) and lo <= d <= hi else (YELLOW if _finite(d) and d >= cfg.CAL_MIN_DIST_M else RED)
            tcol = GREEN if cfg.CAL_MIN_S <= el <= cfg.CAL_MAX_S - 20 else (YELLOW if el <= cfg.CAL_MAX_S else RED)
            self.cal_info.setText(
                f"Tiempo <b style='color:{tcol}'>{el:5.0f} s</b> (5–120) · "
                f"Recorrido <b style='color:{dcol}'>{fmt(d, '{:.1f}')} m</b> ({lo:.0f}–{hi:.0f})<br>"
                f"Quieto {still:.0f} s")
            if not _finite(d) or d < lo:
                hint = (f"Lleve el rover en <b>línea recta</b> {lo:.0f}–{hi:.0f} m con el frente hacia donde "
                        f"camina, sin girarlo más de {cfg.CAL_MAX_TURN_DEG:.0f}°.")
            elif still < cfg.CAL_STILL_S:
                hint = f"Deténgase y espere quieto ~{cfg.CAL_STILL_S:.0f} s (6 posiciones GPS) antes de CAL END."
            else:
                hint = (f"<b>Listo:</b> pulse CAL END. Tenga preparada la diana: la referencia dura "
                        f"{cfg.REF_VALID_S:.0f} s.")
            self.cal_hint.setText(hint)
        elif L.cal_phase == "ref":
            self.cal_info.setText(
                f"Rumbo del tramo <b>{fmt(L.cal_bearing, '{:.0f}')}°</b> · "
                f"distancia <b>{fmt(L.cal_dist, '{:.1f}')} m</b> (medido por la estación)")
            self.cal_hint.setText("Referencia vigente: envíe o reenvíe la diana. Al llegar a 0 s el rover se "
                                  "detiene (seguridad 3) y hay que recalibrar.")
        else:
            self.cal_info.setText("Tiempo — · Recorrido —")
            if L.cal_phase == "vencida":
                self.cal_hint.setText(f"La referencia venció ({cfg.REF_VALID_S:.0f} s). Para seguir navegando: CAL START → "
                                      "caminar → CAL END.")
            elif L.cal_phase == "fallida":
                self.cal_hint.setText("Según tiempos/distancia la calibración probablemente falló "
                                      "(LED LD3: 5 parpadeos). Repita CAL START.")
            else:
                self.cal_hint.setText("Con el rover <b>quieto</b> (fix, ≥8 s sin moverse) pulse CAL START. "
                                      "El giroscopio se calibra solo al encender: no lo mueva los primeros 5 s.")

    def _refresh_target(self, pos):
        tgt = self.target_input()
        if tgt is None:
            self.tgt_info.setText("<span style='color:#64748b'>Sin diana definida</span>")
        elif pos is None:
            self.tgt_info.setText("<span style='color:#64748b'>Sin posición del rover para medir la distancia</span>")
        else:
            d, b = distance_bearing(*pos, *tgt)
            ok = cfg.TARGET_ARRIVAL_M < d <= cfg.FW_TARGET_MAX_M
            col = GREEN if ok else RED
            age = self.state.gps_age()
            self.tgt_info.setText(
                f"<span style='color:{col}'><b>{d:.1f} m</b> · rumbo {b:.0f}°</span> desde la última posición "
                f"<span style='color:#64748b'>(hace {age:.0f} s; el rover navega {cfg.TARGET_ARRIVAL_M:g}–"
                f"{cfg.FW_TARGET_MAX_M:g} m)</span>")
        self._preview()

    # ================================================================== historial
    def refresh_log(self):
        cols = {"En cola": GREY, "Enviando": CYAN, "Enviado": "#86efac", "OK": "#86efac", "Confirmado": GREEN,
                "Error módulo": RED, "Error": RED, "Sin respuesta": YELLOW, "Cancelado": GREY, "Reemplazado": GREY}
        self.tree.clear()
        for c in reversed(self.link.commands[-80:]):
            if c.kind == "AT":
                text = c.line
            elif c.kind == "TARGET":
                text = f"TARGET {c.meta['lat']:.6f}, {c.meta['lon']:.6f}"
            else:
                text = c.kind
            st = c.status + (f" ({c.reply})" if c.reply and c.reply != "+OK" else "")
            it = QtWidgets.QTreeWidgetItem([datetime.fromtimestamp(c.wall_queued).strftime("%H:%M:%S"),
                                            text, str(c.cmd_id or ""), st])
            it.setToolTip(1, c.line)
            it.setForeground(3, QtGui.QBrush(QtGui.QColor(cols.get(c.status, GREY))))
            self.tree.addTopLevelItem(it)


# ============================================================================ consola
class ConsoleWidget(QtWidgets.QWidget):
    """Monitor serie del LoRa de tierra (sustituye al monitor de Arduino)."""

    def __init__(self, link, parent=None):
        super().__init__(parent)
        self.link = link
        self.setStyleSheet(PANEL_STYLE)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 8, 0, 0)
        lay.setSpacing(6)

        top = QtWidgets.QHBoxLayout()
        self.chk_rcv = QtWidgets.QCheckBox("Mostrar telemetría (+RCV)")
        self.chk_rcv.setChecked(True)
        self.chk_scroll = QtWidgets.QCheckBox("Auto-desplazar")
        self.chk_scroll.setChecked(True)
        btn_clear = QtWidgets.QPushButton("Limpiar")
        btn_ping = QtWidgets.QPushButton("PING")
        btn_ping.setToolTip("Envía ATQ|PING. El rover sólo lo cuenta (dbg_lora_ping_recibidos), no responde.")
        btn_q = QtWidgets.QPushButton("Consultar módulo")
        btn_q.setToolTip("Pregunta al LoRa de tierra su dirección, red, banda y parámetros (no cambia nada)")
        btn_cfg = QtWidgets.QPushButton("Configurar módulo…")
        btn_cfg.setToolTip(f"Escribe AT+ADDRESS={cfg.LORA_GROUND_ADDR} y AT+PARAMETER={cfg.LORA_PARAMETER} "
                           "en el LoRa de tierra")
        btn_clear.clicked.connect(lambda: self.view.clear())
        btn_ping.clicked.connect(lambda: self.link.ping())
        btn_q.clicked.connect(self._query)
        btn_cfg.clicked.connect(self._configure)
        for wdg in (btn_ping, btn_q, btn_cfg):
            top.addWidget(wdg)
        top.addStretch(1)
        lay.addLayout(top)
        opts = QtWidgets.QHBoxLayout()
        for wdg in (self.chk_rcv, self.chk_scroll):
            opts.addWidget(wdg)
        opts.addStretch(1)
        opts.addWidget(btn_clear)

        self.view = QtWidgets.QPlainTextEdit(readOnly=True)
        self.view.setMaximumBlockCount(3000)
        lay.addWidget(self.view, 1)
        lay.addLayout(opts)

        row = QtWidgets.QHBoxLayout()
        self.mode = QtWidgets.QComboBox()
        self.mode.addItem("Al rover (AT+SEND)", "atq")
        self.mode.addItem("AT al módulo", "at")
        self.input = QtWidgets.QLineEdit(placeholderText="ATQ|CAL|START|ID=22")
        self.input.returnPressed.connect(self._send)
        self.mode.currentIndexChanged.connect(
            lambda: self.input.setPlaceholderText("ATQ|CAL|START|ID=22" if self.mode.currentData() == "atq"
                                                  else "AT+PARAMETER?"))
        btn = QtWidgets.QPushButton("Enviar", objectName="go")
        btn.clicked.connect(self._send)
        row.addWidget(self.mode)
        row.addWidget(self.input, 1)
        row.addWidget(btn)
        lay.addLayout(row)

    def _stamp(self):
        return datetime.now().strftime("%H:%M:%S.%f")[:-3]

    def _append(self, html):
        sb = self.view.verticalScrollBar()
        at_end = sb.value() >= sb.maximum() - 4
        self.view.appendHtml(html)
        if self.chk_scroll.isChecked() or at_end:
            sb.setValue(sb.maximum())

    @staticmethod
    def _esc(s):
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")

    def append_rx(self, line: str):
        if line.startswith("+RCV=") and not self.chk_rcv.isChecked():
            return
        col = "#94a3b8" if line.startswith("+RCV=") else ("#f43f5e" if line.startswith("+ERR") else "#86efac")
        self._append(f"<span style='color:#475569'>{self._stamp()} ←</span> "
                     f"<span style='color:{col}'>{self._esc(line)}</span>")

    def append_tx(self, line: str):
        self._append(f"<span style='color:#475569'>{self._stamp()} →</span> "
                     f"<span style='color:#ff9440'><b>{self._esc(line)}</b></span>")

    def append_info(self, text: str):
        self._append(f"<span style='color:#475569'>{self._stamp()} ·</span> "
                     f"<span style='color:#facc15'>{self._esc(text)}</span>")

    def _send(self):
        text = self.input.text().strip()
        if not text:
            return
        if self.mode.currentData() == "atq":
            err = check_payload(text)
            if err:
                self.append_info(err)
                return
            ok = self.link.send_payload("ATQ", text)
        else:
            ok = self.link.send_raw(text)
        if ok:
            self.input.clear()

    def _query(self):
        for q in ("AT", "AT+ADDRESS?", "AT+NETWORKID?", "AT+BAND?", "AT+PARAMETER?"):
            self.link.send_raw(q)

    def _configure(self):
        r = QtWidgets.QMessageBox.question(
            self, "Configurar LoRa de tierra",
            f"Se escribirá en el módulo conectado:\n\n  AT+ADDRESS={cfg.LORA_GROUND_ADDR}\n"
            f"  AT+PARAMETER={cfg.LORA_PARAMETER}\n\nEl RYLR998 guarda estos valores aunque se apague. "
            "La red (NETWORKID) y la banda deben coincidir con las del rover (use «Consultar módulo»).\n\n"
            "¿Continuar?")
        if r == QtWidgets.QMessageBox.StandardButton.Yes:
            self.link.send_raw(f"AT+ADDRESS={cfg.LORA_GROUND_ADDR}")
            self.link.send_raw(f"AT+PARAMETER={cfg.LORA_PARAMETER}")
