"""Modelo 3D del rover generado por código (rocker-bogie de 6 ruedas).

Ejes del modelo = ejes del GY-91: x adelante, y izquierda, z arriba. Unidades ~metros.
"""
from __future__ import annotations

import math

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.opengl import shaders
from pyqtgraph.Qt import QtGui

# ----------------------------------------------------------------------------- shaders
_FRAG_HEADER = """
#ifdef GL_ES
precision mediump float;
#endif
"""

_VERT = """
uniform mat4 u_mvp;
uniform mat3 u_normal;
attribute vec4 a_position;
attribute vec3 a_normal;
attribute vec4 a_color;
varying vec4 v_color;
varying vec3 v_normal;
void main() {
    v_normal = normalize(u_normal * a_normal);
    v_color = a_color;
    gl_Position = u_mvp * a_position;
}
"""

LIT = shaders.ShaderProgram("roverLit", [
    shaders.VertexShader(_VERT),
    shaders.FragmentShader(_FRAG_HEADER + """
varying vec4 v_color;
varying vec3 v_normal;
void main() {
    vec3 n = normalize(v_normal);
    if (n.z < 0.0) n = -n;                       // iluminación de dos caras
    vec3 key  = normalize(vec3(0.55, 0.75, 0.80));
    vec3 fill = normalize(vec3(-0.75, 0.10, 0.50));
    float d = max(dot(n, key), 0.0) * 0.75 + max(dot(n, fill), 0.0) * 0.30;
    vec3 h = normalize(key + vec3(0.0, 0.0, 1.0));
    float s = pow(max(dot(n, h), 0.0), 40.0) * 0.45;
    float rim = pow(1.0 - clamp(n.z, 0.0, 1.0), 3.0) * 0.35;
    vec3 rgb = v_color.rgb * (0.30 + d) + vec3(s) + rim * vec3(0.25, 0.70, 1.0);
    gl_FragColor = vec4(rgb, v_color.a);
}
"""),
])

GLOW = shaders.ShaderProgram("roverGlow", [
    shaders.VertexShader(_VERT),
    shaders.FragmentShader(_FRAG_HEADER + """
varying vec4 v_color;
varying vec3 v_normal;
void main() {
    float f = 0.85 + 0.15 * abs(normalize(v_normal).z);
    gl_FragColor = vec4(v_color.rgb * f, v_color.a);
}
"""),
])

# ----------------------------------------------------------------------------- colores
def C(hex_color, a=1.0):
    c = QtGui.QColor(hex_color)
    return (c.redF(), c.greenF(), c.blueF(), a)


WHITE = C("#e9edf3")
GRAPHITE = C("#2b303a")
DARK = C("#171b22")
SILVER = C("#b9c0cc")
ORANGE = C("#ff7a18")
TIRE = C("#24272e")
SOLAR = C("#1c3f9e")
SOLAR_FRAME = C("#9aa6b8")
CYAN = C("#22d3ee")
WARM = C("#fff3c4")
RED = C("#ff3b5c")


# ----------------------------------------------------------------------------- geometría
def _rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class MeshBuilder:
    """Acumula triángulos con color por cara."""

    def __init__(self):
        self.v = []
        self.f = []
        self.c = []
        self.n = 0

    def _add(self, verts, faces, color, R=None, t=(0, 0, 0)):
        verts = np.asarray(verts, float)
        if R is not None:
            verts = verts @ np.asarray(R).T
        verts = verts + np.asarray(t, float)
        self.v.append(verts)
        self.f.append(np.asarray(faces, int) + self.n)
        self.c.append(np.tile(color, (len(faces), 1)))
        self.n += len(verts)

    def box(self, size, center=(0, 0, 0), color=WHITE, R=None):
        sx, sy, sz = (s / 2 for s in size)
        v = [[-sx, -sy, -sz], [sx, -sy, -sz], [sx, sy, -sz], [-sx, sy, -sz],
             [-sx, -sy, sz], [sx, -sy, sz], [sx, sy, sz], [-sx, sy, sz]]
        f = [[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6], [0, 5, 1], [0, 4, 5],
             [1, 6, 2], [1, 5, 6], [2, 7, 3], [2, 6, 7], [3, 4, 0], [3, 7, 4]]
        self._add(v, f, color, R, center)

    def cylinder(self, r1, r2, length, center=(0, 0, 0), axis="z", color=WHITE,
                 segments=24, caps=True, R=None):
        """Cilindro / cono truncado centrado, a lo largo del eje indicado."""
        ang = np.linspace(0, 2 * np.pi, segments, endpoint=False)
        h = length / 2
        bottom = np.c_[r1 * np.cos(ang), r1 * np.sin(ang), np.full(segments, -h)]
        top = np.c_[r2 * np.cos(ang), r2 * np.sin(ang), np.full(segments, h)]
        v = np.vstack([bottom, top, [[0, 0, -h], [0, 0, h]]])
        f = []
        for i in range(segments):
            j = (i + 1) % segments
            f += [[i, j, segments + j], [i, segments + j, segments + i]]
            if caps:
                f += [[2 * segments, j, i], [2 * segments + 1, segments + i, segments + j]]
        base = {"z": np.eye(3), "x": _rot("y", 90), "y": _rot("x", -90)}[axis]
        RR = base if R is None else np.asarray(R) @ base
        self._add(v, f, color, RR, center)

    def sphere(self, r, center=(0, 0, 0), color=WHITE, rows=10, cols=16):
        md = gl.MeshData.sphere(rows=rows, cols=cols, radius=r)
        self._add(md.vertexes(), md.faces(), color, None, center)

    def beam(self, p1, p2, w=0.045, h=0.045, color=SILVER):
        """Viga rectangular entre dos puntos."""
        p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
        d = p2 - p1
        L = np.linalg.norm(d)
        x = d / L
        ref = np.array([0, 0, 1.0]) if abs(x[2]) < 0.9 else np.array([0, 1.0, 0])
        y = np.cross(ref, x)
        y /= np.linalg.norm(y)
        z = np.cross(x, y)
        R = np.c_[x, y, z]
        self.box((L + w * 0.6, w, h), (p1 + p2) / 2, color, R)

    def mesh_item(self, shader=LIT, gl_options="opaque", parent=None):
        md = gl.MeshData(vertexes=np.vstack(self.v), faces=np.vstack(self.f),
                         faceColors=np.vstack(self.c).astype(np.float32))
        item = gl.GLMeshItem(meshdata=md, smooth=False, shader=shader, glOptions=gl_options)
        if parent is not None:
            item.setParentItem(parent)
        return item


# ----------------------------------------------------------------------------- rover
WHEEL_R = 0.16
WHEEL_W = 0.13
WHEEL_X = (0.48, 0.0, -0.48)
WHEEL_Y = 0.53
PIVOT_Z = 0.30          # punto alrededor del cual se inclina el rover


def _wheel_mesh() -> MeshBuilder:
    m = MeshBuilder()
    m.cylinder(WHEEL_R, WHEEL_R, WHEEL_W, axis="y", color=TIRE, segments=28)
    for k in range(14):                                   # tacos de la banda
        a = 360.0 * k / 14
        R = _rot("y", a)
        pos = R @ np.array([0, 0, WHEEL_R])
        m.box((0.032, WHEEL_W + 0.008, 0.026), pos, GRAPHITE, R)
    m.cylinder(0.092, 0.092, WHEEL_W + 0.01, axis="y", color=ORANGE, segments=24)
    for k in range(5):                                    # rayos (hacen visible el giro)
        R = _rot("y", 72.0 * k)
        pos = R @ np.array([0, 0, 0.05])
        m.box((0.022, WHEEL_W + 0.02, 0.10), pos, SILVER, R)
    m.cylinder(0.035, 0.035, WHEEL_W + 0.03, axis="y", color=WHITE, segments=16)
    return m


def _body_mesh() -> MeshBuilder:
    m = MeshBuilder()
    # chasis
    m.box((0.92, 0.62, 0.20), (0, 0, 0.47), WHITE)
    m.box((0.80, 0.52, 0.08), (0, 0, 0.34), GRAPHITE)
    m.box((0.94, 0.012, 0.045), (0, 0.312, 0.47), ORANGE)
    m.box((0.94, 0.012, 0.045), (0, -0.312, 0.47), ORANGE)
    m.box((0.03, 0.52, 0.13), (0.465, 0, 0.47), DARK)            # frente
    m.box((0.03, 0.40, 0.10), (-0.465, 0, 0.47), GRAPHITE)       # parte trasera
    for y in (-0.12, 0.0, 0.12):                                  # rejillas traseras
        m.box((0.035, 0.08, 0.012), (-0.47, y, 0.47), SILVER)

    # panel solar con marco
    m.box((1.10, 0.84, 0.022), (0, 0, 0.592), SOLAR)
    for y in (-0.425, 0.425):
        m.box((1.12, 0.02, 0.03), (0, y, 0.592), SOLAR_FRAME)
    for x in (-0.555, 0.555):
        m.box((0.02, 0.87, 0.03), (x, 0, 0.592), SOLAR_FRAME)
    for x, y in ((0.3, 0.2), (0.3, -0.2), (-0.3, 0.2), (-0.3, -0.2)):
        m.box((0.04, 0.04, 0.03), (x, y, 0.57), GRAPHITE)

    # mástil con cabeza de cámaras
    mx, my = 0.33, 0.20
    m.cylinder(0.026, 0.026, 0.48, (mx, my, 0.84), color=SILVER)
    m.cylinder(0.04, 0.04, 0.04, (mx, my, 0.62), color=ORANGE)
    m.cylinder(0.036, 0.036, 0.04, (mx, my, 1.02), color=ORANGE)
    m.box((0.13, 0.28, 0.11), (mx + 0.01, my, 1.11), WHITE)
    m.box((0.012, 0.25, 0.08), (mx + 0.08, my, 1.11), DARK)
    m.box((0.10, 0.06, 0.05), (mx - 0.02, my, 1.19), GRAPHITE)     # sensor superior

    # antena parabólica
    dx, dy = -0.27, -0.22
    m.cylinder(0.02, 0.02, 0.20, (dx, dy, 0.70), color=SILVER)
    tilt = _rot("y", -35) @ _rot("z", 0)
    m.cylinder(0.03, 0.16, 0.07, (dx - 0.03, dy, 0.84), color=WHITE, segments=28, caps=False, R=tilt)
    m.cylinder(0.008, 0.008, 0.16, (dx - 0.07, dy, 0.89), color=SILVER, R=tilt)

    # antena látigo
    m.cylinder(0.007, 0.007, 0.62, (-0.42, 0.30, 0.91), color=SILVER, segments=8)
    m.cylinder(0.02, 0.02, 0.04, (-0.42, 0.30, 0.62), color=ORANGE, segments=12)

    # brazo robótico plegado al frente (lado derecho)
    sh = np.array([0.40, -0.20, 0.40])
    el = np.array([0.60, -0.20, 0.47])
    wr = np.array([0.62, -0.08, 0.40])
    m.cylinder(0.04, 0.04, 0.06, sh, axis="y", color=ORANGE)
    m.beam(sh, el, 0.04, 0.04, WHITE)
    m.cylinder(0.035, 0.035, 0.06, el, axis="y", color=ORANGE)
    m.beam(el, wr, 0.035, 0.035, WHITE)
    m.box((0.06, 0.07, 0.07), wr, GRAPHITE)

    # suspensión rocker-bogie
    for s in (1, -1):
        ys = s * 0.40
        P = (0.06, ys, 0.42)               # pivote del rocker
        A = (WHEEL_X[0], ys, 0.32)
        B = (-0.24, ys, 0.33)              # pivote del bogie
        Cm = (WHEEL_X[1], ys, 0.29)
        D = (WHEEL_X[2], ys, 0.29)
        m.beam(P, A)
        m.beam(P, B)
        m.beam(B, Cm, 0.04, 0.04)
        m.beam(B, D, 0.04, 0.04)
        for x, top in ((WHEEL_X[0], A), (WHEEL_X[1], Cm), (WHEEL_X[2], D)):
            m.beam(top, (x, ys, WHEEL_R), 0.04, 0.04, GRAPHITE)
            m.cylinder(0.022, 0.022, abs(WHEEL_Y - 0.40), (x, s * (0.40 + WHEEL_Y) / 2, WHEEL_R),
                       axis="y", color=SILVER, segments=12)
        m.cylinder(0.045, 0.045, 0.07, P, axis="y", color=ORANGE)
        m.cylinder(0.04, 0.04, 0.065, B, axis="y", color=ORANGE)
    return m


def _glow_mesh() -> MeshBuilder:
    m = MeshBuilder()
    for y in (0.16, -0.16):                                        # faros
        m.box((0.012, 0.09, 0.035), (0.482, y, 0.50), WARM)
    m.box((0.012, 0.20, 0.012), (0.482, 0, 0.43), CYAN)            # tira LED
    mx, my = 0.33, 0.20
    for dy in (-0.065, 0.065):                                     # lentes de cámara
        m.cylinder(0.026, 0.026, 0.02, (mx + 0.09, my + dy, 1.115), axis="x", color=CYAN)
    m.box((0.012, 0.03, 0.03), (mx + 0.09, my, 1.08), RED)
    for y in (0.20, -0.20):                                        # luces traseras
        m.box((0.012, 0.06, 0.025), (-0.482, y, 0.50), RED)
    return m


class RoverModel:
    def __init__(self, view: gl.GLViewWidget):
        self.root = _body_mesh().mesh_item()
        self.glow = _glow_mesh().mesh_item(shader=GLOW, parent=self.root)

        tip = MeshBuilder()
        tip.sphere(0.028, (-0.42, 0.30, 1.23), RED)
        self.beacon = tip.mesh_item(shader=GLOW, parent=self.root)

        self.solar_lines = self._solar_grid()
        self.solar_lines.setParentItem(self.root)

        wm = _wheel_mesh()
        self.wheels = []
        for s in (1, -1):
            for x in WHEEL_X:
                w = wm.mesh_item(parent=self.root)
                w._pos = (x, s * WHEEL_Y, WHEEL_R)
                self.wheels.append(w)

        view.addItem(self.root)
        self.wheel_angle = 0.0
        self.set_pose(QtGui.QQuaternion())
        self.set_wheel_angle(0.0)

    @staticmethod
    def _solar_grid():
        pts = []
        z = 0.6075
        for x in np.linspace(-0.53, 0.53, 9):
            pts += [(x, -0.41, z), (x, 0.41, z)]
        for y in np.linspace(-0.41, 0.41, 6):
            pts += [(-0.53, y, z), (0.53, y, z)]
        return gl.GLLinePlotItem(pos=np.array(pts), mode="lines",
                                 color=(0.55, 0.78, 1.0, 0.8), width=1.5, antialias=True, glOptions="opaque")

    def set_pose(self, q: QtGui.QQuaternion, lift: float = 0.0):
        tr = pg.Transform3D()
        tr.translate(0, 0, PIVOT_Z + lift)
        tr.rotate(q)
        tr.translate(0, 0, -PIVOT_Z)
        self.root.setTransform(tr)

    def set_wheel_angle(self, rad: float):
        self.wheel_angle = rad
        deg = math.degrees(rad)
        for w in self.wheels:
            tr = pg.Transform3D()
            tr.translate(*w._pos)
            tr.rotate(deg, 0, 1, 0)
            w.setTransform(tr)

    def set_beacon(self, on: bool):
        self.beacon.setVisible(on)
