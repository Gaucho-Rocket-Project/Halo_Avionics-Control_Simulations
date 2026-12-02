"""REQ010.3: compare the quaternion plant with the old Euler plant, open loop.

1. Fly the Euler reference plant closed loop with the existing runner and
   record its command sequence. One extra case uses a synthetic command
   sequence that swings the vehicle to large angles.
2. Replay those commands into both plants, with no controller, from the same
   initial state, using a tight-tolerance integrator.
3. Check position within 1 cm and ZYX angles within 1e-4 rad.

The old plant divides the RCS roll torque by Izz twice (docs/LOG.md). The
"corrected" reference fixes only that term and is what the pass criterion
uses. The raw reference is reported for information.

Temporary: delete this file and euler_reference.py once the check passes.
"""

import sys
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for path in (ROOT, HERE):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from controls.halo_controls import Controls
from euler_reference import EulerRocketSim
from parameters import halo_params
from run import BASE, SCENARIOS
from runner.halo_runner import Runner
from simulation.halo_sim import RocketSim
from simulation.quat import euler_zyx_to_quat, quat_to_euler_zyx

POS_TOL = 0.01
ANGLE_TOL = 1e-4


class CorrectedEulerRocketSim(EulerRocketSim):
    """Euler reference with the roll torque applied as Tau0*f/Izz."""

    def update(self, t, state):
        tau0 = self.Tau0
        self.Tau0 = tau0 * 0.5 * state[12] * self.r**2
        try:
            return super().update(t, state)
        finally:
            self.Tau0 = tau0


def body_rates(angles, euler_rates):
    phi, theta, _ = angles
    dphi, dtheta, dpsi = euler_rates
    return [dphi - dpsi*np.sin(theta),
            dpsi*np.sin(phi)*np.cos(theta) + dtheta*np.cos(phi),
            dpsi*np.cos(phi)*np.cos(theta) - dtheta*np.sin(phi)]


def synthetic_commands(params, t_end=10.0, dt=0.02):
    """Hover throttle with swinging gimbal and RCS pulses, to reach large angles."""
    t = np.arange(dt, t_end + dt/2, dt)
    tc = np.concatenate(([0.0], t))
    hover = 1 - params["m0"] * params["g"] / params["T"]
    u = np.vstack([np.full_like(tc, hover), 0.03*np.sin(tc), 0.03*np.cos(1.3*tc), np.sign(np.sin(2*tc))])
    return t, u


def record(params):
    if params.get("synthetic"):
        return synthetic_commands(params)
    sim = EulerRocketSim(params)
    runner = Runner(Controls(params), sim)
    np.random.seed(params.get("seed", 1))
    runner.solve(State0=list(params["State0"]))
    t = np.asarray(runner.timestamps_cache[0])
    u = np.asarray(runner.controls_cache[0])  # column 0 is the initial command
    return t, u


def replay(sim, y0, t, u):
    """Integrate with the command held between accepted runner steps."""
    edges = np.concatenate(([0.0], t))
    out = []
    y = np.asarray(y0, dtype=float)
    start = 0
    for i in range(1, len(edges)):
        last = i == len(edges) - 1
        if last or np.any(u[:, i] != u[:, start]):
            sim.command = list(u[:, start])
            seg_t = edges[start + 1:i + 1]
            sol = solve_ivp(sim.update, (edges[start], edges[i]), y, t_eval=seg_t,
                            method="DOP853", rtol=1e-10, atol=1e-10)
            out.append(sol.y)
            y = sol.y[:, -1]
            start = i
    return np.hstack(out)


def wrap(a):
    return (a + np.pi) % (2*np.pi) - np.pi


def compare(name, params):
    t, u = record(params)
    s0 = list(params["State0"])
    m0 = params["m0"]
    euler0 = [*s0, m0]
    quat0 = [*s0[0:6], *euler_zyx_to_quat(*s0[6:9]), *body_rates(s0[6:9], s0[9:12]), m0]

    new = replay(RocketSim(params), quat0, t, u)
    new_angles = np.array([quat_to_euler_zyx(new[6:10, k]) for k in range(new.shape[1])]).T
    ok = True
    for label, cls in (("raw", EulerRocketSim), ("corrected", CorrectedEulerRocketSim)):
        old = replay(cls(params), euler0, t, u)
        pos_err = np.max(np.linalg.norm(new[0:3] - old[0:3], axis=0))
        ang_err = np.max(np.abs(wrap(new_angles - old[6:9])), axis=1)
        passed = pos_err < POS_TOL and np.all(ang_err < ANGLE_TOL)
        if label == "corrected":
            ok = passed
            print(f"{'':28s} max |theta| {np.max(np.abs(new_angles[1])):.2f} rad, "
                  f"max |phi| {np.max(np.abs(new_angles[0])):.2f} rad")
        print(f"{name:28s} {label:9s} t_end={t[-1]:6.2f}s  pos {pos_err:.2e} m  "
              f"phi/theta/psi {ang_err[0]:.1e} {ang_err[1]:.1e} {ang_err[2]:.1e} rad  "
              f"{'PASS' if passed else 'FAIL'}")
    return ok


def cases():
    for i, overrides in enumerate(SCENARIOS):
        params = dict(BASE)
        params.update(overrides)
        yield f"hash scenario {i}", params
    params = dict(halo_params)
    params["seed"] = 1
    yield "Halo full flight", params
    params = dict(BASE)
    params.update(SCENARIOS[0])
    params["State0"] = [0, 0, 0, 0, 0, 0, 0, 0.5, 0.5, 0, 0, 0]
    yield "hash base, 0.5 rad tilt", params
    params = dict(params)
    params["t_final"] = 10.0
    params["synthetic"] = True
    yield "synthetic 10 s, large angles", params


def main():
    results = [compare(name, params) for name, params in cases()]
    print("ALL PASS" if all(results) else "FAILURES")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
