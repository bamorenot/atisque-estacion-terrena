"""Filtro de orientación Madgwick (MARG / IMU) y utilidades de cuaterniones.

Convención: cuaternión q = (w, x, y, z) que rota vectores del marco del sensor
al marco tierra. Marco tierra: x = norte magnético, y = oeste, z = arriba.
Con el sensor plano y quieto el acelerómetro mide az = +1 g.
"""
from __future__ import annotations

import math

import numpy as np


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ])


def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_from_euler(roll, pitch, yaw):
    """Ángulos en radianes, secuencia ZYX (yaw, pitch, roll)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def quat_to_matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_to_euler(q):
    """Devuelve (roll, pitch, yaw) en grados."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - x * z))))
    yaw = math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class Madgwick:
    def __init__(self, beta: float = 0.1):
        self.beta = beta
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

    def reset(self):
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

    def update(self, gyr, acc, mag=None, dt=0.05, beta=None):
        """gyr en rad/s, acc en cualquier unidad, mag en cualquier unidad (o None)."""
        beta = self.beta if beta is None else beta
        q0, q1, q2, q3 = self.q
        gx, gy, gz = gyr
        ax, ay, az = acc

        qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)

        an = math.sqrt(ax * ax + ay * ay + az * az)
        if an > 1e-9:
            ax, ay, az = ax / an, ay / an, az / an
            mn = 0.0
            if mag is not None:
                mx, my, mz = mag
                mn = math.sqrt(mx * mx + my * my + mz * mz)

            if mn > 1e-9:
                mx, my, mz = mx / mn, my / mn, mz / mn
                _2q0mx, _2q0my, _2q0mz = 2 * q0 * mx, 2 * q0 * my, 2 * q0 * mz
                _2q1mx = 2 * q1 * mx
                _2q0, _2q1, _2q2, _2q3 = 2 * q0, 2 * q1, 2 * q2, 2 * q3
                _2q0q2, _2q2q3 = 2 * q0 * q2, 2 * q2 * q3
                q0q0, q0q1, q0q2, q0q3 = q0 * q0, q0 * q1, q0 * q2, q0 * q3
                q1q1, q1q2, q1q3 = q1 * q1, q1 * q2, q1 * q3
                q2q2, q2q3, q3q3 = q2 * q2, q2 * q3, q3 * q3

                hx = (mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2
                      + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3)
                hy = (_2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1
                      + my * q2q2 + _2q2 * mz * q3 - my * q3q3)
                _2bx = math.sqrt(hx * hx + hy * hy)
                _2bz = (-_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1
                        + _2q2 * my * q3 - mz * q2q2 + mz * q3q3)
                _4bx, _4bz = 2 * _2bx, 2 * _2bz

                fmx = _2bx * (0.5 - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx
                fmy = _2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my
                fmz = _2bx * (q0q2 + q1q3) + _2bz * (0.5 - q1q1 - q2q2) - mz
                fax = 2 * q1q3 - _2q0q2 - ax
                fay = 2 * q0q1 + _2q2q3 - ay
                faz = 1 - 2 * q1q1 - 2 * q2q2 - az

                s0 = (-_2q2 * fax + _2q1 * fay - _2bz * q2 * fmx
                      + (-_2bx * q3 + _2bz * q1) * fmy + _2bx * q2 * fmz)
                s1 = (_2q3 * fax + _2q0 * fay - 4 * q1 * faz + _2bz * q3 * fmx
                      + (_2bx * q2 + _2bz * q0) * fmy + (_2bx * q3 - _4bz * q1) * fmz)
                s2 = (-_2q0 * fax + _2q3 * fay - 4 * q2 * faz + (-_4bx * q2 - _2bz * q0) * fmx
                      + (_2bx * q1 + _2bz * q3) * fmy + (_2bx * q0 - _4bz * q2) * fmz)
                s3 = (_2q1 * fax + _2q2 * fay + (-_4bx * q3 + _2bz * q1) * fmx
                      + (-_2bx * q0 + _2bz * q2) * fmy + _2bx * q1 * fmz)
            else:
                _2q0, _2q1, _2q2, _2q3 = 2 * q0, 2 * q1, 2 * q2, 2 * q3
                _4q0, _4q1, _4q2 = 4 * q0, 4 * q1, 4 * q2
                _8q1, _8q2 = 8 * q1, 8 * q2
                q0q0, q1q1, q2q2, q3q3 = q0 * q0, q1 * q1, q2 * q2, q3 * q3
                s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay
                s1 = (_4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1
                      + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az)
                s2 = (4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2
                      + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az)
                s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay

            sn = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            if sn > 1e-12:
                qd0 -= beta * s0 / sn
                qd1 -= beta * s1 / sn
                qd2 -= beta * s2 / sn
                qd3 -= beta * s3 / sn

        q = np.array([q0 + qd0 * dt, q1 + qd1 * dt, q2 + qd2 * dt, q3 + qd3 * dt])
        self.q = q / np.linalg.norm(q)
        return self.q
