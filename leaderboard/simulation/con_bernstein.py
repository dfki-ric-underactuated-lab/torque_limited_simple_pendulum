from simple_pendulum.controllers.bernstein.bernstein_controller import BernsteinController
from simple_pendulum.model.pendulum_plant import PendulumPlant

from sim_parameters import (
    mass, length, damping, gravity, coulomb_fric, inertia, torque_limit, dt,
)

name = "bernstein"
leaderboard_config = {
    "csv_path": name + "/sim_swingup.csv",
    "name": name,
    "simple_name": "Bernstein swing-up",
    "short_description": "Two polynomial arcs tracked with inverse dynamics and PD feedback.",
    "readme_path": f"readmes/{name}.md",
    "username": "cyanseek",
}

plant = PendulumPlant(
    mass=mass,
    length=length,
    damping=damping,
    gravity=gravity,
    coulomb_fric=coulomb_fric,
    inertia=inertia,
    torque_limit=torque_limit,
)
controller = BernsteinController(plant, dt=dt)
