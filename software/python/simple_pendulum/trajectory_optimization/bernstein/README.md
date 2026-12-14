# Planning a two-arc swing-up

The planner chooses a turning angle, two durations and the Bernstein
coefficients of the joint angle. It first optimizes the durations, then
rounds them to whole 10 ms control intervals and refits both arcs.

On each arc the first and second derivatives follow from successive
differences of the coefficients. At 81 uniformly spaced points we
constrain the direction of motion and compute the required torque by
inverse dynamics. The friction sign is negative on the backswing and
positive during the rise. The grid constraints leave a small margin
below the 2 Nm motor limit. These are sampled constraints, so the
[feedback controller](../../controllers/bernstein/README.md) still
enforces the limit at every step.

The objective combines duration and peak torque with trapezoidal
estimates of work, absolute torque, squared torque and squared speed.
A penalty on torque differences includes the change of direction and
the transition to balancing. This objective estimates the trade-offs
during planning. The simulation determines the actual score.

## Reproduce the reference

From the repository root, with the simple pendulum package installed,
run the following commands. CasADi provides the IPOPT solver.

```sh
python -m pip install -r software/python/simple_pendulum/trajectory_optimization/bernstein/requirements.txt
python -m simple_pendulum.trajectory_optimization.bernstein.plan
```

The script prints the breakpoints in seconds and the two lists of
coefficients in radians. The controller stores a rounded solution,
so no optimization runs when loading or simulating the entry.
To work with the polynomial directly, import `plan_reference` from
the same module. The model parameters at the start of `plan` match
`leaderboard/simulation/sim_parameters.py`.
