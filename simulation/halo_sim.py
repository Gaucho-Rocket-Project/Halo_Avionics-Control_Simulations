"""Plant: the 14-state rocket (position, velocity, attitude quaternion, body rates, mass). This module does not call the controller.

The runner stores the current command on `sim.command` before each integrator
step. `update` only returns the derivative for the state it is given.
Vehicle numbers come from a params dict supplied by the notebook.
"""

import numpy as np

from simulation.quat import quat_mul, quat_normalize, quat_to_rotmat

class RocketSim:
    def __init__(self, params : dict):
        self.T : float = params["T"]
        self.P_max : float = params["P_max"]
        self.m0 : float = params["m0"]
        self.m_dot : float = params["m_dot"]
        self.g : float = params["g"]
        self.dNoz : float = params["dNoz"]
        self.t_final : float = params["t_final"]
        self.l : float = params["l"]
        self.r : float = params["r"]
        self.Tau0 : float = params["Tau0"]
        self.Cd0 : float = params["Cd0"]
        self.Cl0 : float = params["Cl0"]
        self.S0 : float = params["S0"]
        self.dCoP : float = params["dCoP"]
        self.rho : float = params["rho"]
        self.State0 : list = params["State0"]

        # wind
        self.wind_speed : float = params["wind_speed"]
        self.wind_direction : float = params["wind_direction"]
        self.gust_variance : float = params["gust_variance"]
        self.wind_seed : int | None = params["wind_seed"]
        self.gust_time_constant = 1.0
        self.gust_dt = 0.05

        self.Q_kalman : np.ndarray = params["Q_kalman"]
        self.command = [0, 0, 0, 0]
        self.configure_wind(params["wind_speed"], params["wind_direction"], params["gust_variance"], params["wind_seed"])

    def configure_wind(self, wind_speed, wind_direction, gust_variance, seed):
        """Configure steady horizontal wind and a repeatable filtered gust path.

        ``wind_direction`` is measured in radians from +x toward +y.
        ``gust_variance`` is the long-run variance in (m/s)^2 of each horizontal
        component.  The one-second Ornstein-Uhlenbeck filter avoids feeding
        discontinuous white noise into the adaptive BDF solver.  Pre-generating
        the path also guarantees that repeated derivative evaluations at the
        same time see the same wind.
        """
        if wind_speed < 0:
            raise ValueError("wind_speed must be non-negative")
        if gust_variance < 0:
            raise ValueError("gust_variance must be non-negative")

        self.wind_speed = float(wind_speed)
        self.wind_direction = float(wind_direction)
        self.gust_variance = float(gust_variance)
        self.wind_seed = seed

        end_time = max(float(self.t_final), self.gust_dt)
        self.wind_times = np.arange(0.0, end_time + self.gust_dt, self.gust_dt)
        self.gust_cache = np.zeros((len(self.wind_times), 2))
        if self.gust_variance > 0:
            rng = np.random.default_rng(seed)
            decay = np.exp(-self.gust_dt / self.gust_time_constant)
            noise_scale = np.sqrt(self.gust_variance * (1.0 - decay**2))
            for i in range(1, len(self.wind_times)):
                self.gust_cache[i] = decay * self.gust_cache[i-1] + noise_scale * rng.standard_normal(2)

        self.steady_wind = self.wind_speed * np.array([
            np.cos(self.wind_direction), np.sin(self.wind_direction)
        ])
    
    def wind_at(self, t):
        """Return the horizontal steady-plus-gust wind vector at time ``t``."""
        gust = np.array([
            np.interp(t, self.wind_times, self.gust_cache[:, 0]),
            np.interp(t, self.wind_times, self.gust_cache[:, 1]),
        ])
        return np.array([*(self.steady_wind + gust), 0.0])

    def update(self, t, state):
        x, y, z, dx, dy, dz = state[0:6]
        q = quat_normalize(state[6:10])
        w = np.asarray(state[10:13], dtype=float)
        m = state[13]
        P, gx, gy, f = self.command

        # Aerodynamic loads depend on velocity relative to the air. Preserve
        # ground-relative velocity for the position derivatives returned below.
        v_air = np.array([dx, dy, dz]) - self.wind_at(t)

        dm = (-self.m_dot/self.T) * self.T * (1-P)

        R = quat_to_rotmat(q)
        body_axis = R[:, 2]
        air_speed = np.sqrt(v_air @ v_air)
        if air_speed == 0:
            alpha = 0
        else:
            alpha = np.arccos(np.clip(body_axis @ v_air / air_speed, -1.0, 1.0))

        # Thrust acts along the gimballed nozzle axis, at the nozzle.
        thrust_body = self.T * (1-P) * np.array([
            np.sin(gy)*np.cos(gx), -np.sin(gx), np.cos(gy)*np.cos(gx)
        ])
        # Drag opposes the air velocity. Lift is along the part of the body
        # axis normal to the air velocity, scaled by |v|^2 sin(alpha).
        dyn = 0.5 * self.rho * self.S0
        drag = -dyn * self.Cd0 * air_speed * v_air
        lift = dyn * self.Cl0 * alpha * (body_axis * air_speed**2 - v_air * (v_air @ body_axis))
        aero_world = drag + lift
        aero_body = R.T @ aero_world

        acc = (R @ thrust_body + aero_world) / m - np.array([0.0, 0.0, self.g])

        # Body-frame torques. Nozzle and centre of pressure sit on the body
        # z axis, below the centre of mass for positive dNoz and dCoP.
        nozzle = np.array([0.0, 0.0, -self.dNoz])
        cop = np.array([0.0, 0.0, -self.dCoP])
        torque = np.cross(nozzle, thrust_body) + np.cross(cop, aero_body) + np.array([0.0, 0.0, self.Tau0 * f])

        inertia = m * np.array([self.l**2 / 12, self.l**2 / 12, self.r**2 / 2])
        d_inertia = dm * np.array([self.l**2 / 12, self.l**2 / 12, self.r**2 / 2])
        dw = (torque - d_inertia * w - np.cross(w, inertia * w)) / inertia

        dq = 0.5 * quat_mul(q, [0.0, *w])

        return [dx, dy, dz, *acc, *dq, *dw, dm]
