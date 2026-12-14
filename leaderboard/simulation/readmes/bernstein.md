# Bernstein swing-up

This controller plans the joint angle with two Bernstein polynomials.
The first moves the pendulum away from the target and comes to rest at
the turning point. The second carries it from there to the upright
equilibrium. Separating the two directions gives each arc a fixed sign
for the Coulomb friction term in the offline optimization.

For each 10 ms interval the controller evaluates inverse dynamics at the
reference midpoint. It adds proportional and derivative feedback based
on the current angular and velocity errors and clips the torque to the
motor limit. After the rise it balances with PD feedback alone.

The two arcs were optimized for the simulation model starting at rest
and are included in the controller. The offline optimizer is optional.
Evaluation is limited to simulation.
