"""SOBIT LIGHT in Isaac Sim (running on the host with simulation_interfaces): load the world, spawn the robot
USD, play, then robot.launch.py (sobits_sim_worlds.sim_launch.isaac_minimal)."""
from sobits_sim_worlds import sim_launch as sl


def _graphs_off(context):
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


def generate_launch_description():
    return sl.isaac_minimal(sl.sibling(__file__, 'robot_arguments.py'), _graphs_off)
