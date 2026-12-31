"""Nominal simple pendulum simulation entry."""

from pathlib import Path

import numpy as np

from simple_pendulum.controllers.sampled_swing.controller import SampledSwingController


profile_path = Path(__file__).with_name("sampled_swing.csv")
reference = np.loadtxt(profile_path, delimiter=",", skiprows=1)
controller = SampledSwingController(reference)
name = "sampled_swing"
leaderboard_config = {
    "name": name,
    "simple_name": "Sampled swing",
    "short_description": "Friction-aware torque optimization and local balance feedback",
    "csv_path": name + "/sim_swingup.csv",
    "username": "WangYihao-Nik",
}
