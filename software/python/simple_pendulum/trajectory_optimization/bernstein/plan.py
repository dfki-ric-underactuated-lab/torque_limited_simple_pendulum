"""Fit a backswing and a rise to the simulation model using CasADi/IPOPT."""

from math import comb

import casadi as ca
import numpy as np
from scipy.interpolate import BPoly


def basis(t, degree):
    """Evaluate all Bernstein basis functions at the normalized times t."""
    return np.column_stack([
        comb(degree, i) * (1 - t) ** (degree - i) * t ** i
        for i in range(degree + 1)
    ])


def plan(durations=None):
    """Optimize the arc durations and angles, optionally fixing the durations."""
    mass, length, gravity = 0.57288, 0.5, 9.81
    inertia = mass * length ** 2
    damping, friction = 0.1, 0.093
    degree, intervals = 12, 80
    dt = 0.01
    grid = np.linspace(0.0, 1.0, intervals + 1)
    weights = np.ones(intervals + 1) / intervals
    weights[[0, -1]] *= 0.5

    problem = ca.Opti()
    peak = problem.variable()
    problem.subject_to(problem.bounded(0.5, peak, 1.997))
    problem.set_initial(peak, 1.9)

    times = problem.variable(2)
    problem.subject_to(problem.bounded(0.16, times, 2.8))
    problem.set_initial(times, [0.66, 1.05])
    if durations is not None:
        problem.subject_to(times == durations)

    turn = problem.variable()
    problem.set_initial(turn, -0.85)
    problem.subject_to(problem.bounded(-2.6, turn, 2.6))
    angles = ca.vertcat(0.0, turn, np.pi)
    guess = [0.0, -0.85, np.pi]
    blend = 0.5 * (1 - np.cos(np.linspace(0, np.pi, degree + 1)))

    cost = 0.05 * peak + 0.02 * ca.sum1(times)
    variation = 0
    last_torque = None
    arcs = []
    for i, direction in enumerate([-1, 1]):
        duration = times[i]
        coeff = problem.variable(degree + 1)
        arcs.append(coeff)
        problem.set_initial(coeff, guess[i] + (guess[i + 1] - guess[i]) * blend)

        # Repeated endpoint coefficients give zero velocity. Also impose
        # zero acceleration at the top, where the reference ends.
        problem.subject_to(coeff[:2] == angles[i])
        problem.subject_to(coeff[-2:] == angles[i + 1])
        if i == 1:
            problem.subject_to(coeff[-3] == np.pi)

        v_coeff = degree * ca.diff(coeff) / duration
        a_coeff = (degree - 1) * ca.diff(v_coeff) / duration
        q = basis(grid, degree) @ coeff
        v = basis(grid, degree - 1) @ v_coeff
        acc = basis(grid, degree - 2) @ a_coeff
        problem.subject_to(direction * v[1:-1] >= 0)
        torque = (inertia * acc + mass * gravity * length * ca.sin(q)
                  + damping * v + direction * friction)
        problem.subject_to(problem.bounded(-peak, torque, peak))

        # Trapezoidal quadrature of work, torque and velocity penalties.
        magnitude = ca.sqrt(torque ** 2 + 1e-6)
        running = (0.001 * magnitude * v * direction + 0.005 * magnitude
                   + 0.0025 * torque ** 2 + 0.002 * v ** 2)
        cost += duration * ca.dot(weights, running)
        variation += ca.sumsqr(ca.diff(torque)) * dt * intervals / duration
        if last_torque is not None:
            variation += (torque[0] - last_torque) ** 2
        last_torque = torque[-1]
        problem.subject_to(problem.bounded(-10, coeff, 10))

    # Approximate RMS torque increments over the 10 s run, including
    # the handoff to zero feedforward torque at the end of the rise.
    cost += 0.05 * ca.sqrt((variation + last_torque ** 2 + 1e-8) / 999)
    problem.minimize(100 * cost)
    options = {
        "print_level": 0, "max_iter": 500, "tol": 2e-8,
        "acceptable_tol": 1e-6, "mu_strategy": "adaptive", "bound_relax_factor": 0.0,
    }
    problem.solver("ipopt", {"print_time": False}, options)
    solution = problem.solve()
    return solution.value(times), np.column_stack([solution.value(a) for a in arcs])


def plan_reference():
    """Align the turn and end to control ticks and refit both arcs."""
    times, _ = plan()
    durations = np.round(times, 2)
    _, coefficients = plan(durations)
    return BPoly(coefficients, np.r_[0.0, np.cumsum(durations)])


if __name__ == "__main__":
    reference = plan_reference()
    print("Breakpoints [s]", reference.x.tolist())
    for arc in reference.c.T:
        print([round(float(x), 12) for x in arc])
