REQ001 - executed
REQ002 - executed
REQ003 - executed
REQ006 - executed
REQ010 - old plant roll torque bug: the expanded Euler equations applied the RCS roll torque as `Tau0*f/Izz**2` instead of `Tau0*f/Izz` (the `Tau0*f` term sits inside a bracket that is later divided by `Izz**2`, while the other terms in that bracket carry an extra `Izz`). For Halo, `Izz = 5.7`, so roll authority was 5.7x too weak. The roll controller (`Controls.Roll_control`) already models roll acceleration as `Tau0/Izz`. The quaternion plant applies `Tau0*f` as a body torque, which matches the controller. All other force and torque terms of the old plant match the new one to machine precision at random states.

REQ010 - executed
