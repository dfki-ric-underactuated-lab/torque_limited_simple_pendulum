# Bernstein swing-up

The default reference starts at the downward equilibrium. The pendulum
swings back to about -0.96 rad and comes to rest at 0.61 s. It then rises
to the upright equilibrium at 2.01 s. Each arc is a degree-12 Bernstein
polynomial. Its first two and last two coefficients coincide in pairs,
so the reference velocity is zero at each endpoint.

At time `t` the controller evaluates the model's inverse dynamics at
`t + dt / 2`, then adds PD feedback using the measured state at `t`.
The angular error is wrapped to the shortest rotation. Once the reference
ends, PD feedback holds the pendulum upright. Each command is clipped
to the plant's torque limit.

## Simulation

With the package installed, run the following from the repository root.

```sh
cd leaderboard/simulation
python compute_leaderboard_data.py --controller con_bernstein.py
```

This writes the trajectory and plots under `data/bernstein/`.
To run the controller without animation, use the simulation plant with
the same parameters as the reference.

```python
from simple_pendulum.controllers.bernstein.bernstein_controller import BernsteinController
from simple_pendulum.model.pendulum_plant import PendulumPlant
from simple_pendulum.simulation.simulation import Simulator

plant = PendulumPlant(
    mass=0.57288, length=0.5, damping=0.1, gravity=9.81,
    coulomb_fric=0.093, torque_limit=2.0,
)
controller = BernsteinController(plant, dt=0.01)
times, states, torques = Simulator(plant).simulate(
    t0=0.0, x0=[0.0, 0.0], tf=10.0, dt=0.01, controller=controller,
    integrator="runge_kutta",
)
```

The reference assumes the simulation model, a start near rest and a
10 ms sampling interval. To change the model or the swing, see the
[offline planner](../../trajectory_optimization/bernstein/README.md).
Pass the resulting SciPy `BPoly` as `reference` to the controller.
Only the offline planner requires CasADi.
