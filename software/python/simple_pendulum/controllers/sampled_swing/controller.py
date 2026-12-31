"""Single-joint reference tracking and local PD balance for simulation."""

import numpy as np

from simple_pendulum.controllers.abstract_controller import AbstractController


class SampledSwingController(AbstractController):
    """Track a nominal position, velocity and torque profile at 100 Hz.

    Parameters
    ----------
    profile : array_like, shape (n, 3)
        Reference position, velocity and motor torque at each sample.
    """

    def __init__(self, profile):
        self.dt = 0.01
        self.reference = np.array(profile, dtype=float, copy=True)
        if self.reference.ndim != 2 or self.reference.shape[1] != 3:
            raise ValueError("Expected position, velocity and torque columns")
        if not len(self.reference) or not np.all(np.isfinite(self.reference)):
            raise ValueError("A finite, nonempty profile is required")

    def get_control_output(self, meas_pos, meas_vel, meas_tau=None, meas_time=0.0):
        """Return nominal position, nominal velocity and torque command.

        The command combines a nominal input with error feedback during the
        swing. A local PD controller takes over after the final sample.
        """
        i = max(0, int(round(meas_time / self.dt)))
        if i < len(self.reference) - 1:
            q, v, u = self.reference[i]
            kp, kd = 4.9, 0.8
        else:
            q, v, u = np.pi, 0.0, 0.0
            kp, kd = 7.0, 1.3
        err = (q - np.asarray(meas_pos).item() + np.pi) % (2 * np.pi) - np.pi
        vel = np.asarray(meas_vel).item()
        tau = np.clip(u + kp * err + kd * (v - vel), -2.0, 2.0)
        return float(q), float(v), float(tau)
