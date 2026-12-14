"""Swing up a torque-limited pendulum with a compact angle reference."""

import numpy as np
from scipy.interpolate import BPoly

from simple_pendulum.controllers.abstract_controller import AbstractController


def swingup_reference():
    """Return the offline solution for the simulation leaderboard parameters."""
    # Each column contains Bernstein coefficients of the angle in radians.
    turn = -0.959856411165
    backswing = [
        0.0, 0.0, -0.031945421032, -0.096857558315, -0.179501796060,
        -0.312606924274, -0.388025968475, -0.593465941319, -0.628749104664,
        -0.804819051639, -0.898412521521, turn, turn,
    ]
    rise = [
        turn, turn, -0.632670775172, 0.279306557722, 0.843376581872,
        3.189005232075, 0.468181313489, 3.806734523058, 1.780788034511,
        2.721223535397, np.pi, np.pi, np.pi,
    ]
    return BPoly(np.column_stack([backswing, rise]), [0.0, 0.61, 2.01])


class BernsteinController(AbstractController):
    """Track a polynomial swing-up with inverse dynamics and PD feedback.

    Parameters
    ----------
    plant : PendulumPlant
        Nominal model for feedforward torque and the motor limit.
    dt : float
        Time between consecutive control updates in seconds.
    reference : scipy.interpolate.BPoly, optional
        Planned angle in radians, starting at zero time and ending at rest
        upright. The default uses the simulation leaderboard model.
    kp, kd : float
        Position and velocity feedback gains, in Nm/rad and Nm s/rad.
    """

    def __init__(self, plant, dt=0.01, reference=None, kp=11.0, kd=2.1):
        self.plant = plant
        self.dt = dt
        self.ref = swingup_reference() if reference is None else reference
        self.kp = kp
        self.kd = kd

    def get_control_output(self, meas_pos, meas_vel, meas_tau, meas_time):
        """Return a torque command for the current measured position and velocity."""
        t = float(meas_time)
        pos = float(np.squeeze(meas_pos))
        vel = float(np.squeeze(meas_vel))
        mid = t + 0.5 * self.dt
        if mid < self.ref.x[-1]:
            # Compare measurements at t and hold the midpoint torque for one step.
            q, v = float(self.ref(t)), float(self.ref(t, 1))
            state = [float(self.ref(mid)), float(self.ref(mid, 1))]
            torque = self.plant.inverse_dynamics(state, float(self.ref(mid, 2)))
        else:
            q, v = np.pi, 0.0
            torque = 0.0

        error = (pos - q + np.pi) % (2 * np.pi) - np.pi
        torque -= self.kp * error + self.kd * (vel - v)
        limit = self.plant.torque_limit
        return None, None, float(np.clip(torque, -limit, limit))
