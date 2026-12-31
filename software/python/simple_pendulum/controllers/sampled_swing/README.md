# Sampled swing for the simple pendulum

Yihao WANG (WangYihao-Nik)

This is a nominal simulation controller. The input combines an offline
torque profile with feedback from measured position and angular velocity.
The controller switches to local PD balance at 2.23 s. The torque
command is bounded by 2 Nm.

The offline search starts with an inverse-dynamics swing on a coarse grid.
It then solves a direct trajectory optimization on the simulator's 10 ms
grid using its fourth-order Runge-Kutta equations. The swing initially
moves backward, reverses direction once and approaches upright from below.
The planner imposes a friction sign at each integration stage and checks
that the corresponding velocity has that sign. Several reversal and
arrival times were tested. The objective includes the in-box arrival time,
peak and integrated torque, absolute work, torque variation and squared
torque and speed. SciPy and CasADi with IPOPT were used only offline.

Each row of sampled_swing.csv contains nominal angle in radians, angular
velocity in rad/s and torque in Nm. The feedback gains are 4.9 and 0.8
during the swing, then 7.0 and 1.3 around upright. The reference and
feedback are specific to the official simulated model.

To evaluate from a fresh checkout with the package installed, run
`python compute_leaderboard.py` in `leaderboard/simulation`. A directory
containing only the submitted `con_` entry can be used to evaluate this
controller alone. The implementation requires only NumPy and the base
project at runtime. It makes no claim about real hardware performance.

The reference model is from the
[DFKI RIC simple pendulum repository](https://github.com/dfki-ric-underactuated-lab/torque_limited_simple_pendulum/tree/dbd72be94453939a75e0833ab0da00816daa1329).
