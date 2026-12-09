"""SOBIT LIGHT's own launch arguments (modules, sensors, options), shared by every *_minimal launcher.

The arguments common to all robots (robot_name, world_model, spawn pose, enable_viz, ...) come from
sobits_sim_worlds.sim_launch.common_arguments; sim is gz | isaac | mujoco | real.
"""
from launch.actions import DeclareLaunchArgument

ROBOT_NAME = 'sobit_light'
ENABLE_TF_PREFIX = 'true'
EMPTY_WORLD = ('sobit_light_description', 'worlds/empty_w_physics.sdf')


def module_arguments(sim):
    args = [
        DeclareLaunchArgument('enable_teleop', default_value='false', description='Teleop (joy) through MoveIt'),
        DeclareLaunchArgument('enable_mobile_base', default_value='true',
                              description='Module: Kachaka base (+ base cameras, lidar)'),
        DeclareLaunchArgument('enable_head', default_value='true', description='Module: pan-tilt head (+ head camera)'),
        DeclareLaunchArgument('enable_arm', default_value='true', description='Module: arm'),
        DeclareLaunchArgument('enable_hand', default_value='true', description='Module: hand (+ hand camera)'),
        DeclareLaunchArgument('enable_head_cam_color', default_value='true',
                              description='Sensor: head camera color stream'),
        DeclareLaunchArgument('enable_head_cam_depth', default_value='true',
                              description='Sensor: head camera depth stream (+ points)'),
        DeclareLaunchArgument('enable_hand_cam_color', default_value='true',
                              description='Sensor: hand camera color stream'),
        DeclareLaunchArgument('enable_hand_cam_depth', default_value='true',
                              description='Sensor: hand camera depth stream (+ points)'),
        DeclareLaunchArgument('enable_moveit', default_value='true', description='Start MoveIt'),
        DeclareLaunchArgument('enable_moveit_rviz', default_value='false',
                              description="MoveIt's own planning-scene RViz"),
    ]
    if sim != 'real':  # the Kachaka base publishes these itself on the real robot
        args += [
            DeclareLaunchArgument('enable_front_cam_color', default_value='true', description='Sensor: base front camera'),
            DeclareLaunchArgument('enable_back_cam_color', default_value='true', description='Sensor: base back camera'),
            DeclareLaunchArgument('enable_lidar', default_value='true', description='Sensor: base lidar'),
        ]
    if sim == 'mujoco':
        args.append(DeclareLaunchArgument(
            'mujoco_plugins_config', default_value='',
            description="mujoco_ros2_control plugins YAML ('' = sobit_light_bringup/config/mujoco_plugins.yaml)"))
    if sim == 'gz':
        args.append(DeclareLaunchArgument('enable_imu', default_value='true', description='Sensor: base IMU'))
    return args
