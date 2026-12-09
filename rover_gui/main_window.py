"""Ventana principal de la estación terrena del rover."""
from __future__ import annotations

import math
import os
import time


from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from . import config as cfg
from .commands import CommandLink
from .mission_panel import ConsoleWidget, MissionPanel
from .sources import (Recorder, ReplaySource, SerialSource, SimulatorSource,
                      list_serial_ports)
from .state import EARTH_R, TelemetryState
from .widgets import ACCENT, CYAN, Card, RoverView, SensorPlot, TrackView, fmt

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

STYLE = """
QMainWindow, QWidget#central { background:#0b1020; }
QWidget { color:#e2e8f0; font-family:'Segoe UI'; font-size:10pt; }
QFrame#topbar { background:#0e1528; border-bottom:1px solid #1e293b; }
QLabel#appTitle { font-size:15pt; font-weight:700; color:#f8fafc; }
QLabel#appSub { color:#64748b; font-size:9pt; }
QLabel#sep { color:#1e293b; font-size:18pt; }
QPushButton, QComboBox {
    background:#16203a; border:1px solid #273449; border-radius:7px;
    padding:6px 12px; min-height:20px;
}
QPushButton:hover, QComboBox:hover { border-color:#22d3ee; }
QPushButton:disabled, QComboBox:disabled { color:#475569; border-color:#1e293b; }
QPushButton#primary { background:#ff7a18; color:#111; font-weight:700; border:none; }
QPushButton#primary:hover { background:#ff9440; }
QPushButton#danger:checked { background:#e11d48; color:white; border:none; font-weight:700; }
QPushButton:checked { background:#164e63; border-color:#22d3ee; }
QComboBox QAbstractItemView { background:#16203a; selection-background-color:#164e63; }
QProgressBar { background:#16203a; border:1px solid #273449; border-radius:6px; height:10px;
               text-align:center; font-size:8pt; }
QProgressBar::chunk { background:#22d3ee; border-radius:5px; }
QFrame#card { background:#111830; border:1px solid #1e293b; border-radius:12px; }
QLabel#cardTitle { font-size:9pt; font-weight:700; letter-spacing:1px; }
QLabel#cardLabel { color:#94a3b8; font-size:9pt; }
QLabel#cardValue { font-family:'Consolas'; font-size:11pt; font-weight:600; }
QLabel#cardValueBig { font-family:'Consolas'; font-size:17pt; font-weight:700; color:#f8fafc; }
QLabel#cardUnit { color:#64748b; font-size:8pt; min-width:30px; }
QLabel#hud { background:rgba(11,16,32,190); border:1px solid #22d3ee55; border-radius:8px;
             padding:7px 12px; font-family:'Consolas'; font-size:12pt; color:#f8fafc; }
QLabel#badge { background:rgba(11,16,32,190); border:1px solid; border-radius:8px;
               padding:6px 12px; font-weight:700; letter-spacing:1px; }
QLabel#hint { color:#64748b; font-size:8pt; background:transparent; }
QSplitter::handle { background:#0b1020; }
QStatusBar { background:#0e1528; color:#94a3b8; border-top:1px solid #1e293b; }
QScrollArea { border:none; background:transparent; }
"""

MODE_COLORS = {"serial": "#22c55e", "sim": "#a78bfa", "replay": CYAN}
MODE_NAMES = {"serial": "EN VIVO · LoRa", "sim": "SIMULADOR", "replay": "REPRODUCCIÓN"}


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ATISQUE · Estación terrena")
        self.resize(1760, 960)
        self.setStyleSheet(STYLE)

        self.state = TelemetryState()
        self.recorder = Recorder(os.path.join(BASE_DIR, cfg.RECORD_DIR))
        self.link = CommandLink(os.path.join(BASE_DIR, cfg.RECORD_DIR), self)
        self.source = None
        self.mode = None
        self._last_tick = time.perf_counter()
        self._tick_n = 0

        central = QtWidgets.QWidget(objectName="central")
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self._build_topbar())

        body = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        body.setContentsMargins(10, 10, 10, 10)
        root.addWidget(body, 1)

        # izquierda: 3D + gráficas
        left = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        self.view3d = RoverView()
        left.addWidget(self.view3d)
        plots = QtWidgets.QWidget()
        pl = QtWidgets.QHBoxLayout(plots)
        pl.setContentsMargins(0, 8, 0, 0)
        pl.setSpacing(8)
        self.plot_acc = SensorPlot("Acelerómetro", "g")
        self.plot_gyr = SensorPlot("Giroscopio", "°/s")
        for p in (self.plot_acc, self.plot_gyr):
            pl.addWidget(p)
        self.console = ConsoleWidget(self.link)
        self.bottom_tabs = QtWidgets.QTabWidget()
        self.bottom_tabs.addTab(plots, "Gráficas")
        self.bottom_tabs.addTab(self.console, "Consola LoRa")
        left.addWidget(self.bottom_tabs)
        left.setSizes([560, 300])
        body.addWidget(left)

        # derecha: trayectoria + tarjetas
        right = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        track_box = QtWidgets.QWidget()
        tl = QtWidgets.QVBoxLayout(track_box)
        tl.setContentsMargins(8, 0, 0, 0)
        self.track_view = TrackView()
        tl.addWidget(self.track_view)
        right.addWidget(track_box)
        right.addWidget(self._build_cards())
        right.setSizes([420, 480])
        body.addWidget(right)

        # columna de misión
        self.mission = MissionPanel(self.link, self.state)
        body.addWidget(self.mission)
        self.body = body
        self._sized = False

        self.track_view.picked.connect(self._on_map_pick)
        self.mission.pick_toggled.connect(self.track_view.set_pick_mode)
        self.link.tx_line.connect(self.console.append_tx)
        self.link.message.connect(lambda m: (self.status.showMessage(m, 6000), self.console.append_info(m)))
        self.link.changed.connect(self.mission.refresh_log)

        self.status = self.statusBar()
        self.rec_label = QtWidgets.QLabel("")
        self.status.addPermanentWidget(self.rec_label)
        self.status.showMessage("Listo. Conecte el receptor LoRa o inicie el simulador.")

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(int(1000 / cfg.GUI_FPS))

        self.refresh_ports()
        self._update_controls()
        # buscar adaptadores nuevos cada 2 s mientras no hay conexión
        self.port_timer = QtCore.QTimer(self)
        self.port_timer.timeout.connect(lambda: self.mode != "serial" and self.refresh_ports(auto=True))
        self.port_timer.start(2000)

    # ================================================================== UI
    def _build_topbar(self):
        bar = QtWidgets.QFrame(objectName="topbar")
        lay = QtWidgets.QHBoxLayout(bar)
        lay.setContentsMargins(16, 10, 16, 10)
        lay.setSpacing(8)

        titles = QtWidgets.QVBoxLayout()
        titles.setSpacing(0)
        t = QtWidgets.QLabel("ATISQUE <span style='color:#ff7a18'>·</span> Estación terrena",
                             objectName="appTitle")
        s = QtWidgets.QLabel("LoRa RYLR998 · telemetría y comandos · GY-91 · GPS", objectName="appSub")
        t.setMinimumWidth(t.sizeHint().width())
        titles.addWidget(t)
        titles.addWidget(s)
        lay.addLayout(titles)
        lay.addSpacing(18)

        # serial
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(150)
        self.port_combo.setSizeAdjustPolicy(QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.port_combo.setMinimumContentsLength(14)
        self.port_combo.setToolTip("Puerto del adaptador TTL-USB del LoRa receptor")
        self.btn_refresh = QtWidgets.QPushButton("⟳")
        self.btn_refresh.setToolTip("Actualizar lista de puertos")
        self.btn_refresh.clicked.connect(lambda: self.refresh_ports())
        self.baud_combo = QtWidgets.QComboBox()
        for b in cfg.BAUD_RATES:
            self.baud_combo.addItem(str(b), b)
        self.baud_combo.setCurrentText(str(cfg.DEFAULT_BAUD))
        self.btn_connect = QtWidgets.QPushButton("Conectar", objectName="primary")
        self.btn_connect.clicked.connect(self.toggle_serial)
        for w in (self.port_combo, self.btn_refresh, self.baud_combo, self.btn_connect):
            lay.addWidget(w)

        lay.addWidget(QtWidgets.QLabel("│", objectName="sep"))
        self.btn_sim = QtWidgets.QPushButton("Simulador")
        self.btn_sim.setCheckable(True)
        self.btn_sim.setToolTip("Rover virtual para probar la interfaz sin hardware")
        self.btn_sim.clicked.connect(self.toggle_sim)
        lay.addWidget(self.btn_sim)

        lay.addWidget(QtWidgets.QLabel("│", objectName="sep"))
        self.btn_rec = QtWidgets.QPushButton("● Grabar", objectName="danger")
        self.btn_rec.setCheckable(True)
        self.btn_rec.setToolTip("Guardar la telemetría en un CSV dentro de la carpeta 'grabaciones'")
        self.btn_rec.clicked.connect(self.toggle_record)
        self.btn_open = QtWidgets.QPushButton("Abrir grabación…")
        self.btn_open.clicked.connect(self.open_replay)
        self.btn_pause = QtWidgets.QPushButton("Pausa")
        self.btn_pause.setCheckable(True)
        self.btn_pause.setToolTip("Pausar / reanudar la reproducción")
        self.btn_pause.clicked.connect(self.toggle_pause)
        self.speed_combo = QtWidgets.QComboBox()
        for s in (0.5, 1, 2, 5, 10):
            self.speed_combo.addItem(f"{s:g}×", s)
        self.speed_combo.setCurrentIndex(1)
        self.speed_combo.currentIndexChanged.connect(self._speed_changed)
        self.progress = QtWidgets.QProgressBar()
        self.progress.setFixedWidth(90)
        self.progress.setFormat("%p%")
        for w in (self.btn_rec, self.btn_open, self.btn_pause, self.speed_combo, self.progress):
            lay.addWidget(w)

        lay.addStretch(1)
        self.btn_reset = QtWidgets.QPushButton("Reiniciar recorrido")
        self.btn_reset.clicked.connect(self.reset_track)
        self.btn_cam = QtWidgets.QPushButton("Vista inicial")
        self.btn_cam.clicked.connect(lambda: self.view3d.reset_camera())
        lay.addWidget(self.btn_reset)
        lay.addWidget(self.btn_cam)
        return bar

    def _build_cards(self):
        w = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(w)
        g.setContentsMargins(8, 8, 0, 0)
        g.setSpacing(8)
        self.card_att = Card("Orientación", [("roll", "Roll", "°"), ("pitch", "Pitch", "°"),
                                             ("hdg", "Rumbo", "°")], ACCENT, big=True)
        self.card_link = Card("Enlace LoRa", [("state", "Estado", ""), ("pkts", "Paquetes", ""),
                                              ("rate", "Periodo", "s"), ("err", "Errores", ""),
                                              ("rssi", "RSSI", "dBm"), ("snr", "SNR", "dB"),
                                              ("age", "Último", "s")], "#a78bfa")
        self.card_acc = Card("Acelerómetro", [("x", "X", "g"), ("y", "Y", "g"), ("z", "Z", "g"),
                                              ("n", "|a|", "g")], "#f43f5e")
        self.card_gyr = Card("Giroscopio", [("x", "X", "°/s"), ("y", "Y", "°/s"), ("z", "Z", "°/s")],
                             "#22c55e")
        self.card_env = Card("BMP280", [("temp", "Temperatura", "°C"), ("pres", "Presión", "hPa"),
                                        ("alt", "Altitud", "m")], "#facc15")
        self.card_gps = Card("GPS", [("fix", "Estado", ""), ("lat", "Latitud", "°"), ("lon", "Longitud", "°"),
                                     ("dist", "Recorrido", "m"), ("spd", "Velocidad", "km/h"),
                                     ("gt", "Hora UTC", ""),
                                     ("sats", "Satélites", ""), ("hdop", "HDOP", ""),
                                     ("galt", "Altitud GPS", "m"), ("pts", "Puntos", "")], CYAN)
        g.addWidget(self.card_att, 0, 0)
        g.addWidget(self.card_gps, 0, 1)
        g.addWidget(self.card_acc, 1, 0)
        g.addWidget(self.card_gyr, 1, 1)
        g.addWidget(self.card_env, 2, 0, 1, 2)
        g.addWidget(self.card_link, 3, 0, 1, 2)
        for c in range(2):
            g.setColumnStretch(c, 1)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(w)
        return scroll

    # ================================================================== fuentes
    @staticmethod
    def _is_usb_serial(desc: str) -> bool:
        d = (desc or "").lower()
        return "bluetooth" not in d and any(k in d for k in ("cp210", "ch340", "ch341", "ftdi", "pl2303",
                                                             "usb", "uart", "serial"))

    def refresh_ports(self, auto=False):
        ports = list_serial_ports()
        if auto and ports == getattr(self, "_ports", None):
            return
        old = getattr(self, "_ports", None) or []
        self._ports = ports
        current = self.port_combo.currentData()
        self.port_combo.clear()
        # adaptadores USB-TTL primero; los puertos Bluetooth al final
        ports = sorted(ports, key=lambda p: not self._is_usb_serial(p[1]))
        for dev, desc in ports:
            label = f"{dev} — {desc}" if desc and desc != dev else dev
            self.port_combo.addItem(label, dev)
            self.port_combo.setItemData(self.port_combo.count() - 1, label, QtCore.Qt.ItemDataRole.ToolTipRole)
        if self.port_combo.count() == 0:
            self.port_combo.addItem("(sin puertos)", None)
        new = [d for d, _ in ports if d not in {o[0] for o in old}]
        usb = [d for d, desc in ports if self._is_usb_serial(desc)]
        pick = next((d for d in new if d in usb), None) or (current if current else (usb[0] if usb else None))
        idx = self.port_combo.findData(pick)
        if idx >= 0:
            self.port_combo.setCurrentIndex(idx)
        if auto and new:
            self.status.showMessage(f"Puerto detectado: {', '.join(new)}", 6000)

    def toggle_serial(self):
        if self.mode == "serial":
            self.stop_source()
            return
        port = self.port_combo.currentData()
        if not port:
            self.status.showMessage("No hay puerto seleccionado. Conecte el adaptador TTL-USB y pulse ⟳.")
            return
        self.start_source(SerialSource(port, self.baud_combo.currentData()), "serial")

    def toggle_sim(self):
        if self.mode == "sim":
            self.stop_source()
        else:
            self.start_source(SimulatorSource(), "sim")

    def open_replay(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Abrir grabación", os.path.join(BASE_DIR, cfg.RECORD_DIR), "CSV (*.csv)")
        if not path:
            return
        src = ReplaySource(path, self.speed_combo.currentData())
        src.progress.connect(lambda i, n: (self.progress.setMaximum(n), self.progress.setValue(i)))
        self.start_source(src, "replay")

    def start_source(self, src, mode):
        self.stop_source()
        self.state.reset()
        self.track_view.clear_track()
        self.progress.setValue(0)
        self.source, self.mode = src, mode
        src.frame_received.connect(self._on_frame)
        src.raw_line.connect(self.link.on_raw_line)
        src.raw_line.connect(self.console.append_rx)
        self.link.attach(src)
        src.bad_frame.connect(self._on_bad_frame)
        src.status.connect(self.status.showMessage)
        src.finished.connect(lambda s=src: self._on_source_finished(s))
        src.start()
        self._update_controls()

    def stop_source(self):
        src = self.source
        self.source, self.mode = None, None
        self.link.detach()
        if src is not None:
            src.stop()
        if self.recorder.active:
            self.toggle_record(False)
        self._update_controls()

    def _on_source_finished(self, src):
        if src is self.source:
            self.source, self.mode = None, None
            self.link.detach()
            if self.recorder.active:
                self.toggle_record(False)
            self._update_controls()

    def _update_controls(self):
        m = self.mode
        self.btn_connect.setText("Desconectar" if m == "serial" else "Conectar")
        self.btn_sim.setChecked(m == "sim")
        self.btn_rec.setEnabled(m in ("serial", "sim"))
        self.btn_rec.setChecked(self.recorder.active)
        self.btn_pause.setEnabled(m == "replay")
        if m != "replay":
            self.btn_pause.setChecked(False)
            self.btn_pause.setText("Pausa")
        for w in (self.port_combo, self.baud_combo, self.btn_refresh):
            w.setEnabled(m != "serial")
        if m:
            self.view3d.set_badge(MODE_NAMES[m], MODE_COLORS[m])
        else:
            self.view3d.set_badge("SIN DATOS", "#64748b")

    # ================================================================== grabación / reproducción
    def toggle_record(self, checked):
        if checked and not self.recorder.active:
            path = self.recorder.start()
            self.status.showMessage(f"Grabando en {path}")
        elif not checked and self.recorder.active:
            self.recorder.stop()
            self.status.showMessage(f"Grabación guardada: {self.recorder.path} ({self.recorder.count} tramas)")
            self.rec_label.setText("")
        self.btn_rec.setChecked(self.recorder.active)

    def toggle_pause(self, checked):
        if isinstance(self.source, ReplaySource):
            self.source.paused = checked
            self.btn_pause.setText("Reanudar" if checked else "Pausa")

    def _speed_changed(self):
        if isinstance(self.source, ReplaySource):
            self.source.speed = self.speed_combo.currentData()

    def reset_track(self):
        self.state.track.reset()
        self.track_view.clear_track()

    # ================================================================== mapa ↔ coordenadas
    def _local(self, lat, lon):
        tr = self.state.track
        return tr.to_local(lat, lon) if tr.origin is not None else None

    def _on_map_pick(self, e, n):
        tr = self.state.track
        if tr.origin is None:
            self.status.showMessage("Todavía no hay posición GPS: no se puede elegir en el mapa.", 4000)
            return
        lat0, lon0 = tr.origin
        lat = lat0 + math.degrees(n / EARTH_R)
        lon = lon0 + math.degrees(e / (EARTH_R * tr.coslat))
        self.mission.set_target_input(lat, lon)

    def _update_map_overlays(self):
        tv, L, tr = self.track_view, self.link, self.state.track
        if tr.origin is None:
            tv.set_target(None)
            tv.set_cal()
            return
        rover = tr.current
        if L.target:
            lat, lon, i = L.target
            tv.set_target(self._local(lat, lon), rover, f"DIANA · ID {i}")
        elif self.mission.target_input():
            tv.set_target(self._local(*self.mission.target_input()), rover, "sin enviar", sent=False)
        else:
            tv.set_target(None)
        if L.cal_phase in ("calibrando", "ref") and L.cal_start_pos:
            end = L.cal_end_pos if L.cal_phase == "ref" else self.state.position()
            tv.set_cal(self._local(*L.cal_start_pos), self._local(*end) if end else None)
        else:
            tv.set_cal()

    # ================================================================== datos
    def _on_frame(self, frame):
        self.state.process(frame)
        self.link.on_frame(frame)
        if self.recorder.active:
            self.recorder.write(frame)

    def _on_bad_frame(self, msg):
        self.state.add_error()
        self.status.showMessage(f"Trama descartada — {msg}", 3000)

    # ================================================================== refresco
    def _tick(self):
        now = time.perf_counter()
        dt = now - self._last_tick
        self._last_tick = now
        self._tick_n += 1
        st = self.state

        stale = st.seconds_since_last() > cfg.LINK_TIMEOUT_S
        self.view3d.set_orientation(st.quaternion)
        self.view3d.set_speed(0.0 if stale else st.track.speed)
        self.view3d.tick(dt)

        if self._tick_n % 3:              # tarjetas y gráficas a ~10 Hz
            return

        hdg = st.heading if math.isfinite(st.heading) else -st.yaw
        self.view3d.set_attitude_text(st.roll, st.pitch, -hdg)
        self._update_cards(stale)
        self.mission.refresh(stale)

        win = cfg.PLOT_SECONDS_SLOW if st.slow else cfg.PLOT_SECONDS
        self.plot_acc.set_window(win)
        self.plot_gyr.set_window(win)

        arrays = st.plot_arrays()
        if arrays is not None:
            t, acc, gyr, _ = arrays
            self.plot_acc.set_data(t, acc)
            self.plot_gyr.set_data(t, gyr)

        tr = st.track
        self.track_view.update_track(tr, math.radians(90.0 - hdg))
        self._update_map_overlays()

        if self.recorder.active:
            self.rec_label.setText(f"<span style='color:#f43f5e'>● REC</span> {self.recorder.count} tramas")

    def _update_cards(self, stale):
        st, f = self.state, self.state.last
        self.card_att.set("roll", f"{st.roll:+.1f}")
        self.card_att.set("pitch", f"{st.pitch:+.1f}")
        # sin magnetómetro: rumbo del rover (si lo reporta) o del recorrido GPS
        self.card_att.set("hdg", fmt(st.heading, "{:.1f}"))

        if self.mode is None:
            self.card_link.set("state", "Desconectado", "#64748b")
        elif stale:
            self.card_link.set("state", "Sin señal", "#f43f5e")
        else:
            self.card_link.set("state", "Recibiendo", "#22c55e")
        self.card_link.set("pkts", str(st.frames))
        hz = st.rate_hz()
        self.card_link.set("rate", f"{1.0 / hz:.1f}" if hz > 0 else "—")
        self.card_link.set("err", str(st.errors), "#f43f5e" if st.errors else None)
        age = st.seconds_since_last()
        self.card_link.set("age", "—" if not math.isfinite(age) else f"{age:.1f}",
                           "#f43f5e" if age > cfg.LINK_TIMEOUT_S and math.isfinite(age) else None)
        if f is None:
            return
        self.card_link.set("rssi", fmt(f.rssi, "{:.0f}"))
        self.card_link.set("snr", fmt(f.snr, "{:.0f}"))

        self.card_acc.set("x", fmt(f.ax, "{:+.3f}"))
        self.card_acc.set("y", fmt(f.ay, "{:+.3f}"))
        self.card_acc.set("z", fmt(f.az, "{:+.3f}"))
        self.card_acc.set("n", fmt(math.sqrt(f.ax ** 2 + f.ay ** 2 + f.az ** 2), "{:.3f}"))
        self.card_gyr.set("x", fmt(f.gx, "{:+.2f}"))
        self.card_gyr.set("y", fmt(f.gy, "{:+.2f}"))
        self.card_gyr.set("z", fmt(f.gz, "{:+.2f}"))
        self.card_env.set("temp", fmt(f.temp, "{:.2f}"))
        self.card_env.set("pres", fmt(f.pres, "{:.2f}"))
        self.card_env.set("alt", fmt(st.altitude, "{:.1f}"))

        tr = st.track
        if f.gps_valid:
            self.card_gps.set("fix", "Con fix", "#22c55e")
        else:
            self.card_gps.set("fix", "Sin fix", "#facc15")
        self.card_gps.set("lat", fmt(tr.lat, "{:.6f}"))
        self.card_gps.set("lon", fmt(tr.lon, "{:.6f}"))
        self.card_gps.set("dist", f"{tr.distance:.1f}")
        # SPD del GPS (km/h, sentencia VTG); si no viene, la calculada con las posiciones
        spd = f.gps_speed if math.isfinite(f.gps_speed) else tr.speed * 3.6
        self.card_gps.set("spd", f"{spd:.2f}")
        gt = f.gps_time
        if math.isfinite(gt) and gt > 0:
            hh, mm, ss = int(gt // 10000), int(gt // 100 % 100), int(gt % 100)
            self.card_gps.set("gt", f"{hh:02d}:{mm:02d}:{ss:02d}")
        else:
            self.card_gps.set("gt", "—")
        self.card_gps.set("sats", fmt(f.sats, "{:.0f}"))
        self.card_gps.set("hdop", fmt(f.hdop, "{:.2f}"))
        self.card_gps.set("galt", fmt(f.gps_alt, "{:.1f}"))
        self.card_gps.set("pts", str(len(tr.east)))

    # ==================================================================
    def showEvent(self, ev):
        super().showEvent(ev)
        if not self._sized:                 # reparto inicial: 3D · mapa/datos · misión
            self._sized = True
            w = max(self.body.width(), 1200)
            self.body.setSizes([int(w * 0.36), int(w * 0.33), int(w * 0.31)])

    def closeEvent(self, ev):
        self.timer.stop()
        self.stop_source()
        super().closeEvent(ev)
