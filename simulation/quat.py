"""Unit quaternion helpers. Quaternions are [w, x, y, z], scalar first.

An attitude quaternion `q` rotates body-frame vectors into the world frame.
Euler angles use the ZYX convention, R = Rz(psi) Ry(theta) Rx(phi).
"""

import math

import numpy as np


def quat_mul(p, q):
    """Hamilton product p ⊗ q."""
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return np.array([
        pw*qw - px*qx - py*qy - pz*qz,
        pw*qx + px*qw + py*qz - pz*qy,
        pw*qy - px*qz + py*qw + pz*qx,
        pw*qz + px*qy - py*qx + pz*qw,
    ])


def quat_normalize(q):
    q = np.asarray(q, dtype=float)
    return q / np.sqrt(q @ q)


def quat_to_rotmat(q):
    """Body-to-world rotation matrix of a unit quaternion."""
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)],
    ])


def quat_to_euler_zyx(q):
    """Return phi, theta, psi with R = Rz(psi) Ry(theta) Rx(phi)."""
    w, x, y, z = q
    phi = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    theta = math.asin(max(-1.0, min(1.0, 2*(w*y - z*x))))
    psi = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return phi, theta, psi


def euler_zyx_to_quat(phi, theta, psi):
    """Quaternion for R = Rz(psi) Ry(theta) Rx(phi)."""
    cr, sr = math.cos(phi / 2), math.sin(phi / 2)
    cp, sp = math.cos(theta / 2), math.sin(theta / 2)
    cy, sy = math.cos(psi / 2), math.sin(psi / 2)
    return np.array([
        cr*cp*cy + sr*sp*sy,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
    ])
