"""Unit tests for simulation/quat.py.

Run from the repo root: python -m unittest discover -s tests/hash_tests/unit_tests
"""

import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from simulation.quat import (euler_zyx_to_quat, quat_mul, quat_normalize,
                             quat_to_euler_zyx, quat_to_rotmat)


def euler_rotmat(phi, theta, psi):
    cx, sx = np.cos(phi), np.sin(phi)
    cy, sy = np.cos(theta), np.sin(theta)
    cz, sz = np.cos(psi), np.sin(psi)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def random_angles(rng, n):
    phi = rng.uniform(-np.pi, np.pi, n) * 0.999
    theta = rng.uniform(-np.pi / 2, np.pi / 2, n) * 0.99
    psi = rng.uniform(-np.pi, np.pi, n) * 0.999
    return zip(phi, theta, psi)


class QuatTests(unittest.TestCase):
    def test_euler_round_trip(self):
        rng = np.random.default_rng(0)
        for angles in random_angles(rng, 2000):
            back = quat_to_euler_zyx(euler_zyx_to_quat(*angles))
            np.testing.assert_allclose(back, angles, rtol=0, atol=1e-12)

    def test_rotmat_matches_euler(self):
        rng = np.random.default_rng(1)
        for angles in random_angles(rng, 2000):
            R = quat_to_rotmat(euler_zyx_to_quat(*angles))
            np.testing.assert_allclose(R, euler_rotmat(*angles), rtol=0, atol=1e-12)

    def test_mul_composes_rotations(self):
        rng = np.random.default_rng(2)
        for _ in range(500):
            p = quat_normalize(rng.standard_normal(4))
            q = quat_normalize(rng.standard_normal(4))
            np.testing.assert_allclose(quat_to_rotmat(quat_mul(p, q)),
                                       quat_to_rotmat(p) @ quat_to_rotmat(q), rtol=0, atol=1e-12)

    def test_normalize(self):
        q = quat_normalize([1.0, 2.0, -3.0, 4.0])
        self.assertAlmostEqual(float(q @ q), 1.0, places=15)

    def test_kinematics_body_rates(self):
        """q̇ = ½ q ⊗ [0, ω] at constant body ω gives q0 ⊗ exp(½ ω t)."""
        rng = np.random.default_rng(3)
        for _ in range(20):
            q0 = quat_normalize(rng.standard_normal(4))
            w = rng.standard_normal(3)
            t = 2.0
            sol = solve_ivp(lambda _, q: 0.5 * quat_mul(q, [0.0, *w]), (0, t), q0,
                            rtol=1e-12, atol=1e-14, method="DOP853")
            angle = np.linalg.norm(w) * t
            step = np.array([np.cos(angle / 2), *(np.sin(angle / 2) * w / np.linalg.norm(w))])
            np.testing.assert_allclose(sol.y[:, -1], quat_mul(q0, step), rtol=0, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
