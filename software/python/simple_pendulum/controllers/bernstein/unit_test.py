import unittest

import numpy as np

from simple_pendulum.controllers.bernstein.bernstein_controller import (
    BernsteinController,
    swingup_reference,
)
from simple_pendulum.model.pendulum_plant import PendulumPlant
from simple_pendulum.simulation.simulation import Simulator


class TestBernsteinController(unittest.TestCase):
    def setUp(self):
        self.plant = PendulumPlant(
            mass=0.57288, length=0.5, damping=0.1, gravity=9.81,
            coulomb_fric=0.093, torque_limit=2.0,
        )
        self.controller = BernsteinController(self.plant)

    def test_reference(self):
        ref = swingup_reference()
        self.assertAlmostEqual(ref(0.0), 0.0)
        self.assertAlmostEqual(ref(ref.x[-1]), np.pi)
        np.testing.assert_allclose(ref(ref.x, 1), 0.0, atol=1e-10)
        # BPoly evaluates the right arc at a knot. Check its left limit too.
        turn = ref.x[1]
        self.assertAlmostEqual(ref(turn - 1e-10), ref(turn))
        self.assertAlmostEqual(ref(turn - 1e-10, 1), 0.0)
        self.assertAlmostEqual(ref(ref.x[-1], 2), 0.0)

    def test_balance(self):
        control = self.controller.get_control_output
        self.assertEqual(control(-np.pi, 0.0, None, 3.0), (None, None, 0.0))
        self.assertAlmostEqual(control(np.pi + 0.1, 0.0, None, 3.0)[2], -1.1)
        self.assertAlmostEqual(control(np.pi, -0.1, None, 3.0)[2], 0.21)
        self.assertEqual(control(np.pi, -5.0, None, 3.0)[2], self.plant.torque_limit)
        self.assertEqual(control(np.pi, 5.0, None, 3.0)[2], -self.plant.torque_limit)

    def test_swingup(self):
        for x0 in ([0.0, 0.0], [0.05, -0.1], [-0.05, 0.1]):
            with self.subTest(x0=x0):
                sim = Simulator(self.plant)
                times, states, torques = sim.simulate(
                    t0=0.0, x0=x0, tf=10.0, dt=0.01, controller=self.controller,
                    integrator="runge_kutta",
                )
                self.assertLessEqual(np.max(np.abs(torques)), self.plant.torque_limit)
                tail = np.asarray(states)[np.asarray(times) >= 5.0]
                self.assertTrue(np.all(np.abs(tail[:, 0] - np.pi) < 0.02))
                self.assertTrue(np.all(np.abs(tail[:, 1]) < 0.2))


if __name__ == "__main__":
    unittest.main()
