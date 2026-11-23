"""SOBIT LIGHT in any simulator: simulator:=gz | isaac | mujoco picks launch/include/<sim>_minimal.launch.py;
the other arguments are theirs (ros2 launch sobit_light_bringup sim_minimal.launch.py --show-args)."""
from sobits_sim_worlds import sim_launch as sl


def generate_launch_description():
    return sl.sim_minimal('sobit_light_bringup')
