"""SOBIT LIGHT in MuJoCo: world + robot MJCF merged into one scene, run by robot.launch.py's ros2_control."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction

from sobits_sim_worlds import sim_launch as sl

robot = sl.sibling(__file__, 'robot_arguments.py')


def generate_launch_description():
    return LaunchDescription([
        *sl.common_arguments('mujoco', robot.ROBOT_NAME, robot.ENABLE_TF_PREFIX, robot.ROBOT_COORDS_Z),
        *robot.module_arguments('mujoco'),
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context, *args, **kwargs):
    scene = sl.mujoco_scene(context, sl.arg(context, 'robot_name'))
    return [
        sl.robot_launch(context, robot.PACKAGE, 'mujoco', robot.module_names('mujoco'), extra={
            'mujoco_model': scene,
            'mujoco_headless': sl.arg_bool(context, 'headless'),
        }),
        *sl.viewer(context, robot.ROBOT_NAME, use_sim_time=True),
    ]
