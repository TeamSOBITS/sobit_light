"""SOBIT LIGHT's own launch arguments (modules, sensors, options) and Isaac Sim hooks, for sim_minimal and real_minimal.

The arguments common to all robots (robot_name, world_model, spawn pose, enable_viz, ...) come from
sobits_sim_worlds.sim_launch.common_arguments; sim is gz | isaac | mujoco | real.
"""
from launch.actions import DeclareLaunchArgument

from sobits_sim_worlds import sim_launch as sl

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
        DeclareLaunchArgument('head_cam_type', default_value='d435',
                              description='Head camera model: d435 | d415 (both exist on SOBIT LIGHT units)'),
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


# ---------------------------------------------------------------- Isaac Sim (sobits_sim_worlds.sim_launch)

def isaac_graphs_off(context):
    """Sensor graphs of the robot USD for the disabled enable_* flags (names follow the descriptor sensors)."""
    graphs = []
    for cam in ('head', 'hand'):
        graphs += sl.camera_graphs(context, f'{cam}_camera', f'enable_{cam}_cam_color', f'enable_{cam}_cam_depth')
    for flag, graph in (('enable_front_cam_color', 'ROS2_Camera_camera_front'),
                        ('enable_back_cam_color', 'ROS2_Camera_camera_rear'),
                        ('enable_lidar', 'ROS2_Lidar_lidar')):
        if not sl.is_true(sl.arg(context, flag)):
            graphs.append(graph)
    return graphs
