"""Widgets de la interfaz: vista 3D, trayectoria 2D, gráficas de sensores y tarjetas de datos."""
from __future__ import annotations

import math

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from . import config as cfg
from .rover_model import WHEEL_R, RoverModel

BG = "#0b1020"
PANEL = "#111830"
ACCENT = "#ff7a18"
CYAN = "#22d3ee"
AXIS_COLORS = ("#f43f5e", "#22c55e", "#3b82f6")


# ============================================================================ 3D
_STROKES = {   # letras de trazos en una caja 0..0.8 x 0..1
    "N": [[(0, 0), (0, 1), (0.8, 0), (0.8, 1)]],
    "S": [[(0.8, 0.88), (0.6, 1), (0.2, 1), (0, 0.85), (0, 0.62), (0.2, 0.5), (0.6, 0.5),
           (0.8, 0.38), (0.8, 0.14), (0.6, 0), (0.2, 0), (0, 0.12)]],
    "E": [[(0.8, 1), (0, 1), (0, 0), (0.8, 0)], [(0, 0.5), (0.6, 0.5)]],
    "O": [[(0.4 + 0.4 * math.cos(a), 0.5 + 0.5 * math.sin(a))
           for a in np.linspace(0, 2 * np.pi, 25)]],
}


def _ground_letter(letter, angle, radius, color, size=0.22):
    """Letra dibujada con líneas sobre el suelo, legible desde el centro mirando hacia afuera."""
    v = np.array([math.cos(angle), math.sin(angle)])       # 'arriba' de la letra (radial)
    u = np.array([v[1], -v[0]])                             # 'derecha' de la letra
    center = v * radius
    segs = []
    for stroke in _STROKES[letter]:
        pts = [center + ((px - 0.4) * u + (py - 0.5) * v) * size for px, py in stroke]
        for a, b in zip(pts[:-1], pts[1:]):
            segs += [(a[0], a[1], 0.005), (b[0], b[1], 0.005)]
    return gl.GLLinePlotItem(pos=np.array(segs), mode="lines", color=color, width=3, antialias=True)


class RoverView(gl.GLViewWidget):
    CAM = dict(distance=4.2, elevation=22, azimuth=35)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setBackgroundColor(BG)
        self.setCameraPosition(**self.CAM)
        self.opts["center"] = QtGui.QVector3D(0, 0, 0.45)
        self.setMinimumSize(420, 320)

        self._build_ground()
        self.rover = RoverModel(self)

        self._q_display = QtGui.QQuaternion()
        self._q_target = QtGui.QQuaternion()
        self.speed = 0.0
        self._t = 0.0

        self.hud = QtWidgets.QLabel(self)
        self.hud.setObjectName("hud")
        self.hud.move(14, 14)
        self.badge = QtWidgets.QLabel(self)
        self.badge.setObjectName("badge")
        self.set_badge("SIN DATOS", "#64748b")
        self.set_attitude_text(0, 0, 0)

        hint = QtWidgets.QLabel("Arrastrar: rotar · Rueda: zoom · Ctrl+arrastrar: mover", self)
        hint.setObjectName("hint")
        hint.adjustSize()
        self._hint = hint

    def _build_ground(self):
        grid = gl.GLGridItem()
        grid.setSize(12, 12)
        grid.setSpacing(0.5, 0.5)
        grid.setColor((34, 211, 238, 45))
        self.addItem(grid)

        # anillo de brújula
        ang = np.linspace(0, 2 * np.pi, 120)
        for r, a in ((1.25, 0.65), (1.32, 0.25)):
            ring = np.c_[r * np.cos(ang), r * np.sin(ang), np.full_like(ang, 0.004)]
            self.addItem(gl.GLLinePlotItem(pos=ring, color=(0.13, 0.83, 0.93, a), width=2,
                                           antialias=True, mode="line_strip"))
        ticks = []
        for k in range(36):
            a = math.radians(k * 10)
            r2 = 1.17 if k % 9 == 0 else 1.21
            ticks += [(1.25 * math.cos(a), 1.25 * math.sin(a), 0.004),
                      (r2 * math.cos(a), r2 * math.sin(a), 0.004)]
        self.addItem(gl.GLLinePlotItem(pos=np.array(ticks), mode="lines",
                                       color=(0.13, 0.83, 0.93, 0.7), width=1.5))
        # marco tierra: x = norte, y = oeste
        grey = (0.80, 0.85, 0.92, 0.85)
        for letter, ang, col in (("N", 0, (1.0, 0.48, 0.09, 1.0)), ("O", 90, grey),
                                 ("S", 180, grey), ("E", 270, grey)):
            self.addItem(_ground_letter(letter, math.radians(ang), 1.6, col))

        # sombra
        sh = np.linspace(0, 2 * np.pi, 48, endpoint=False)
        verts = np.vstack([[0, 0, 0.002], np.c_[0.78 * np.cos(sh), 0.55 * np.sin(sh), np.full(48, 0.002)]])
        faces = np.array([[0, 1 + i, 1 + (i + 1) % 48] for i in range(48)])
        md = gl.MeshData(vertexes=verts, faces=faces)
        shadow = gl.GLMeshItem(meshdata=md, color=(0, 0, 0, 0.45), shader=None,
                               glOptions="translucent", smooth=False, computeNormals=False)
        self.addItem(shadow)

    # ------------------------------------------------------------------ API
    def set_orientation(self, q):
        """q = (w, x, y, z) del filtro de orientación."""
        self._q_target = QtGui.QQuaternion(float(q[0]), float(q[1]), float(q[2]), float(q[3]))

    def set_speed(self, v: float):
        self.speed = v

    def set_attitude_text(self, roll, pitch, yaw):
        self.hud.setText(
            f"<span style='color:#94a3b8'>ROLL</span> <b>{roll:+6.1f}°</b>&nbsp;&nbsp;"
            f"<span style='color:#94a3b8'>PITCH</span> <b>{pitch:+6.1f}°</b>&nbsp;&nbsp;"
            f"<span style='color:#94a3b8'>RUMBO</span> <b>{(-yaw) % 360:5.1f}°</b>")
        self.hud.adjustSize()

    def set_badge(self, text, color):
        self.badge.setText(f"● {text}")
        self.badge.setStyleSheet(f"color:{color}; border-color:{color};")
        self.badge.adjustSize()
        self._place_overlays()

    def reset_camera(self):
        self.setCameraPosition(**self.CAM)
        self.opts["center"] = QtGui.QVector3D(0, 0, 0.45)
        self.update()

    def tick(self, dt: float):
        self._t += dt
        self._q_display = QtGui.QQuaternion.slerp(self._q_display, self._q_target, min(1.0, dt * 10))
        self.rover.set_pose(self._q_display)
        self.rover.set_wheel_angle(self.rover.wheel_angle + self.speed / WHEEL_R * dt)
        self.rover.set_beacon(int(self._t * 1.5) % 2 == 0)

    # ------------------------------------------------------------------
    def _place_overlays(self):
        self.badge.move(self.width() - self.badge.width() - 14, 14)
        if hasattr(self, "_hint"):
            self._hint.move(14, self.height() - self._hint.height() - 10)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self._place_overlays()


# ============================================================================ trayectoria
class TrackView(pg.PlotWidget):
    picked = QtCore.Signal(float, float)       # (este, norte) clic en modo "elegir diana"

    def __init__(self, parent=None):
        super().__init__(parent, background=PANEL)
        self.setAspectLocked(True)
        self.showGrid(x=True, y=True, alpha=0.18)
        self.setLabel("bottom", "Este", units="m")
        self.setLabel("left", "Norte", units="m")
        self.getPlotItem().setTitle("<span style='color:#e2e8f0;font-size:11pt'>Trayectoria GPS</span>")
        for ax in ("bottom", "left"):
            self.getAxis(ax).setPen(pg.mkPen("#334155"))
            self.getAxis(ax).setTextPen(pg.mkPen("#94a3b8"))

        self.glow = self.plot(pen=pg.mkPen(CYAN + "40", width=9))
        self.path = self.plot(pen=pg.mkPen(CYAN, width=2.5))
        self.start = pg.ScatterPlotItem(size=13, brush=pg.mkBrush("#22c55e"), pen=pg.mkPen("w", width=1.5))
        self.rover = pg.ScatterPlotItem(size=26, brush=pg.mkBrush(ACCENT), pen=pg.mkPen("w", width=1.5))
        self.addItem(self.start)
        self.addItem(self.rover)
        self.no_fix = pg.TextItem("Esperando fix GPS…", color="#94a3b8", anchor=(0.5, 0.5))
        self.addItem(self.no_fix)
        self.setRange(xRange=(-10, 10), yRange=(-10, 10))
        self._arrows: dict[int, QtGui.QPainterPath] = {}

        # --- misión: diana, radio de llegada, calibración
        yellow = "#facc15"
        # el círculo del límite del firmware no cuenta para el auto-zoom
        self.tgt_max = pg.PlotDataItem(pen=pg.mkPen(yellow + "40", width=1, style=QtCore.Qt.PenStyle.DashLine))
        self.getPlotItem().addItem(self.tgt_max, ignoreBounds=True)
        # puntos invisibles que obligan a mostrar al menos ±12 m alrededor del rover
        self.pad = pg.ScatterPlotItem(size=0, pen=None, brush=None)
        self.addItem(self.pad)
        self.tgt_ring = self.plot(pen=pg.mkPen(yellow, width=1.5, style=QtCore.Qt.PenStyle.DashLine))
        self.tgt_line = self.plot(pen=pg.mkPen(yellow + "aa", width=1.5, style=QtCore.Qt.PenStyle.DotLine))
        self.tgt = pg.ScatterPlotItem(size=22, symbol="star", brush=pg.mkBrush(yellow), pen=pg.mkPen("#111", width=1))
        self.tgt_label = pg.TextItem("", color=yellow, anchor=(0.5, 1.6))
        self.cal_line = self.plot(pen=pg.mkPen("#a78bfa", width=2, style=QtCore.Qt.PenStyle.DashLine))
        self.cal_pts = pg.ScatterPlotItem(size=11, brush=pg.mkBrush("#a78bfa"), pen=pg.mkPen("w", width=1))
        for it in (self.tgt, self.tgt_label, self.cal_pts):
            self.addItem(it)
        self.pick_mode = False
        self.scene().sigMouseClicked.connect(self._on_click)

    def _arrow(self, heading_rad: float) -> QtGui.QPainterPath:
        """Flecha apuntando en la dirección dada (0 = este, antihorario)."""
        key = int(round(math.degrees(heading_rad) / 5.0)) % 72
        if key not in self._arrows:
            p = QtGui.QPainterPath()
            p.moveTo(0.5, 0)
            p.lineTo(-0.42, 0.36)
            p.lineTo(-0.2, 0)
            p.lineTo(-0.42, -0.36)
            p.closeSubpath()
            self._arrows[key] = QtGui.QTransform().rotate(-key * 5.0).map(p)
        return self._arrows[key]

    # ------------------------------------------------------------------ misión
    def set_pick_mode(self, on: bool):
        self.pick_mode = on
        self.setCursor(QtCore.Qt.CursorShape.CrossCursor if on else QtCore.Qt.CursorShape.ArrowCursor)

    def _on_click(self, ev):
        if not self.pick_mode or ev.button() != QtCore.Qt.MouseButton.LeftButton:
            return
        vb = self.getPlotItem().vb
        if not vb.sceneBoundingRect().contains(ev.scenePos()):
            return
        p = vb.mapSceneToView(ev.scenePos())
        self.picked.emit(p.x(), p.y())

    @staticmethod
    def _circle(e, n, r, k=64):
        a = np.linspace(0, 2 * np.pi, k)
        return e + r * np.cos(a), n + r * np.sin(a)

    def set_target(self, tgt, rover=None, label="", sent=True):
        """tgt = (e, n) en metros locales o None; rover = (e, n) para la línea."""
        if tgt is None:
            for c in (self.tgt_ring, self.tgt_line, self.tgt_max):
                c.setData([], [])
            self.tgt.setData([], [])
            self.tgt_label.setText("")
            return
        e, n = tgt
        self.tgt.setData([e], [n], brush=pg.mkBrush("#facc15" if sent else "#facc1555"))
        self.tgt_ring.setData(*self._circle(e, n, cfg.TARGET_ARRIVAL_M))
        self.tgt_max.setData(*self._circle(e, n, cfg.FW_TARGET_MAX_M, 128))
        self.tgt_label.setText(label)
        self.tgt_label.setPos(e, n)
        if rover is not None:
            self.tgt_line.setData([rover[0], e], [rover[1], n])
        else:
            self.tgt_line.setData([], [])

    def set_cal(self, start=None, end=None):
        pts = [p for p in (start, end) if p is not None]
        self.cal_pts.setData([p[0] for p in pts], [p[1] for p in pts])
        if start is not None and end is not None:
            self.cal_line.setData([start[0], end[0]], [start[1], end[1]])
        else:
            self.cal_line.setData([], [])

    def clear_track(self):
        self.pad.setData([], [])
        self.path.setData([], [])
        self.glow.setData([], [])
        self.start.setData([], [])
        self.rover.setData([], [])
        self.no_fix.setVisible(True)
        self.enableAutoRange()

    def update_track(self, track, heading_rad: float):
        if track.current is None:
            return
        self.no_fix.setVisible(False)
        e = track.east + [track.current[0]]
        n = track.north + [track.current[1]]
        self.path.setData(e, n)
        self.glow.setData(e, n)
        cx, cy = track.current
        self.pad.setData([cx - 12, cx + 12], [cy - 12, cy + 12])
        self.start.setData([track.east[0]], [track.north[0]])
        self.rover.setData([track.current[0]], [track.current[1]], symbol=self._arrow(heading_rad))


# ============================================================================ gráficas
class SensorPlot(pg.PlotWidget):
    def __init__(self, title, units, parent=None):
        super().__init__(parent, background=PANEL)
        self.getPlotItem().setTitle(f"<span style='color:#e2e8f0;font-size:10pt'>{title}</span> "
                                    f"<span style='color:#64748b;font-size:9pt'>[{units}]</span>")
        self.showGrid(x=True, y=True, alpha=0.15)
        self.window_s = cfg.PLOT_SECONDS
        self.setXRange(-self.window_s, 0, padding=0)
        self.setMouseEnabled(x=False, y=True)
        self.getPlotItem().enableAutoRange(axis="y")
        self.getPlotItem().setAutoVisible(y=True)
        for ax in ("bottom", "left"):
            self.getAxis(ax).setPen(pg.mkPen("#334155"))
            self.getAxis(ax).setTextPen(pg.mkPen("#94a3b8"))
        self.getAxis("bottom").setLabel("s")
        self.addLegend(offset=(-6, 4), labelTextColor="#cbd5e1", labelTextSize="8pt",
                       colCount=3, brush=pg.mkBrush(PANEL + "c0"))
        self.curves = [self.plot(pen=pg.mkPen(c, width=1.6), name=n)
                       for c, n in zip(AXIS_COLORS, ("x", "y", "z"))]
        self.setMinimumHeight(150)

    def set_window(self, seconds: float):
        if seconds != self.window_s:
            self.window_s = seconds
            self.setXRange(-seconds, 0, padding=0)

    def set_data(self, t, xyz):
        for i, c in enumerate(self.curves):
            c.setData(t, xyz[:, i], symbol="o" if self.window_s > cfg.PLOT_SECONDS else None,
                      symbolSize=4, symbolBrush=c.opts["pen"].color(), symbolPen=None)


# ============================================================================ tarjetas
class Card(QtWidgets.QFrame):
    def __init__(self, title: str, rows, accent=CYAN, big=False, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(12, 9, 12, 10)
        lay.setSpacing(5)
        t = QtWidgets.QLabel(title.upper())
        t.setObjectName("cardTitle")
        t.setStyleSheet(f"color:{accent}; border-bottom:1px solid {accent}55; padding-bottom:3px;")
        lay.addWidget(t)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(3)
        lay.addLayout(grid)
        lay.addStretch(1)
        self.values: dict[str, QtWidgets.QLabel] = {}
        for r, (key, label, unit) in enumerate(rows):
            name = QtWidgets.QLabel(label)
            name.setObjectName("cardLabel")
            val = QtWidgets.QLabel("—")
            val.setObjectName("cardValueBig" if big else "cardValue")
            val.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
            u = QtWidgets.QLabel(unit)
            u.setObjectName("cardUnit")
            grid.addWidget(name, r, 0)
            grid.addWidget(val, r, 1)
            grid.addWidget(u, r, 2)
            self.values[key] = val
        grid.setColumnStretch(1, 1)

    def set(self, key: str, text: str, color: str | None = None):
        lbl = self.values[key]
        lbl.setText(text)
        lbl.setStyleSheet(f"color:{color};" if color else "")


def fmt(v, spec="{:.2f}"):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "—"
    return spec.format(v)
