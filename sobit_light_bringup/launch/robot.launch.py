import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, Shutdown, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.conditions import LaunchConfigurationEquals
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node, SetRemap

import xacro
import yaml


def sim_depth_float_topic(raw_topic):
    """Where a simulator publishes its 32FC1 depth (metres): depth/image_raw -> depth/image_float.
    sobits_sim_worlds' sim_depth_to_mm republishes it as 16UC1 millimetres on the descriptor's raw topic, the encoding
    of the real drivers (and the descriptor's). Topics without _raw (the Kachaka cameras' depth_unused) stay as they
    are."""
    return raw_topic.replace('_raw', '_float')


def realsense_remaps(robot_name, cam):
    """The RealSense driver's depth and point cloud names -> the descriptor's (depth/image_raw, depth/points), as on
    SOBIT HOME, so the real robot and the simulators publish the same topics."""
    base = f'/{robot_name}/{cam}/depth/'
    pairs = [('image_rect_raw' + t, 'image_raw' + t) for t in ('', '/compressed', '/compressedDepth', '/theora', '/zstd')]
    pairs.append(('color/points', 'points'))
    return [SetRemap(src=base + a, dst=base + b) for a, b in pairs]


def _descriptor_depth_ranges(robot_id):
    """{camera: (min_m, max_m)} of the robot descriptor's depth streams with a range_m"""
    from sobits_robot_descriptor import load
    return {cam.name: tuple(cam.depth.range_m) for cam in load(robot_id).cameras
            if cam.depth and cam.depth.range_m}


def _mujoco_plugin_params(path, robot_name, cameras_on, enable_lidar, frame_prefix):
    """mujoco_plugins.yaml with the enable_* flags applied: the CameraPlugin renders every MJCF
    camera, so disabled ones are only polled; the lidar plugin is dropped without the lidar."""
    with open(path) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    plugins = params['mujoco_plugins']
    for cam, on in cameras_on.items():
        plugins['cameras'][cam]['policy'] = 'streaming' if on else 'polled'
    if not enable_lidar:
        del plugins['lidars']
    for label in plugins.values():
        for sensor in label.values():
            if isinstance(sensor, dict):
                sensor['frame_name'] = frame_prefix + sensor['frame_name']
                # The plugin renders 32FC1 depth: to the float topic, converted to the descriptor's raw topic
                if 'depth_topic' in sensor:
                    sensor['depth_topic'] = sim_depth_float_topic(sensor['depth_topic'])
                # Relative topics would land under /<robot_name>/<label>/
                for key in [k for k in sensor if k.endswith('topic')]:
                    sensor[key] = f'/{robot_name}/{sensor[key]}'
    return params


def generate_launch_description():
    arg_robot_name = DeclareLaunchArgument('robot_name', default_value='sobit_light')
    arg_mujoco_plugins_config = DeclareLaunchArgument(
        'mujoco_plugins_config', default_value='',
        description="simulator:=mujoco only: plugins YAML ('' = this package's config/mujoco_plugins.yaml)")

    arg_robot_coords_x = DeclareLaunchArgument('robot_coords_x', default_value='0')
    arg_robot_coords_y = DeclareLaunchArgument('robot_coords_y', default_value='0')
    arg_robot_coords_z = DeclareLaunchArgument('robot_coords_z', default_value='0')
    arg_robot_coords_Y = DeclareLaunchArgument('robot_coords_Y', default_value='0')

    arg_enable_mobile_base = DeclareLaunchArgument('enable_mobile_base', default_value='True')
    arg_enable_head        = DeclareLaunchArgument('enable_head', default_value='True')
    arg_enable_arm         = DeclareLaunchArgument('enable_arm', default_value='True')
    arg_enable_hand        = DeclareLaunchArgument('enable_hand', default_value='True')

    arg_simulator                 = DeclareLaunchArgument(
        'simulator', default_value='none',
        description="none (real hardware) | gz | isaac (started externally) | mujoco")
    arg_mujoco_model              = DeclareLaunchArgument(
        'mujoco_model', default_value='',
        description='simulator:=mujoco only: absolute path of the MJCF scene (world + robot)')
    arg_mujoco_headless           = DeclareLaunchArgument(
        'mujoco_headless', default_value='false',
        description='simulator:=mujoco only: run without the Simulate window')
    arg_enable_front_cam_color = DeclareLaunchArgument('enable_front_cam_color', default_value='True')
    arg_enable_back_cam_color  = DeclareLaunchArgument('enable_back_cam_color', default_value='True')
    arg_enable_head_cam_color  = DeclareLaunchArgument('enable_head_cam_color', default_value='True')
    arg_enable_head_cam_depth  = DeclareLaunchArgument('enable_head_cam_depth', default_value='True')
    arg_enable_hand_cam_color  = DeclareLaunchArgument('enable_hand_cam_color', default_value='True')
    arg_enable_hand_cam_depth  = DeclareLaunchArgument('enable_hand_cam_depth', default_value='True')
    arg_enable_lidar           = DeclareLaunchArgument('enable_lidar', default_value='True')
    arg_enable_imu             = DeclareLaunchArgument('enable_imu', default_value='True')


    arg_enable_tf_prefix = DeclareLaunchArgument('enable_tf_prefix', default_value='True')

    arg_enable_moveit   = DeclareLaunchArgument('enable_moveit', default_value='True')
    arg_enable_teleop   = DeclareLaunchArgument('enable_teleop', default_value='False')
    arg_enable_moveit_rviz = DeclareLaunchArgument('enable_moveit_rviz', default_value='false')

    return LaunchDescription([
        arg_robot_name,
        arg_mujoco_plugins_config,
        arg_robot_coords_x,
        arg_robot_coords_y,
        arg_robot_coords_z,
        arg_robot_coords_Y,
        arg_enable_mobile_base,
        arg_enable_head,
        arg_enable_arm,
        arg_enable_hand,
        arg_simulator,
        arg_mujoco_model,
        arg_mujoco_headless,
        arg_enable_front_cam_color,
        arg_enable_back_cam_color,
        arg_enable_head_cam_color,
        arg_enable_head_cam_depth,
        arg_enable_hand_cam_color,
        arg_enable_hand_cam_depth,
        arg_enable_lidar,
        arg_enable_imu,
        arg_enable_tf_prefix,
        arg_enable_moveit,
        arg_enable_teleop,
        arg_enable_moveit_rviz,
        OpaqueFunction(function = launch_gz),
    ])


def _bool(val):
    """Normalize CLI true/True/1 → True, false/False/0 → False."""
    return val.lower() in ('true', '1', 'yes')


def launch_gz(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)

    robot_coords_x = LaunchConfiguration('robot_coords_x').perform(context)
    robot_coords_y = LaunchConfiguration('robot_coords_y').perform(context)
    robot_coords_z = LaunchConfiguration('robot_coords_z').perform(context)
    robot_coords_Y = LaunchConfiguration('robot_coords_Y').perform(context)

    enable_mobile_base = _bool(LaunchConfiguration('enable_mobile_base').perform(context))
    enable_head        = _bool(LaunchConfiguration('enable_head').perform(context))
    enable_arm         = _bool(LaunchConfiguration('enable_arm').perform(context))
    enable_hand        = _bool(LaunchConfiguration('enable_hand').perform(context))

    enable_front_cam_color = _bool(LaunchConfiguration('enable_front_cam_color').perform(context))
    enable_back_cam_color  = _bool(LaunchConfiguration('enable_back_cam_color').perform(context))
    enable_head_cam_color  = _bool(LaunchConfiguration('enable_head_cam_color').perform(context))
    enable_head_cam_depth  = _bool(LaunchConfiguration('enable_head_cam_depth').perform(context))
    enable_hand_cam_color  = _bool(LaunchConfiguration('enable_hand_cam_color').perform(context))
    enable_hand_cam_depth  = _bool(LaunchConfiguration('enable_hand_cam_depth').perform(context))
    enable_lidar           = _bool(LaunchConfiguration('enable_lidar').perform(context))
    enable_imu             = _bool(LaunchConfiguration('enable_imu').perform(context))
    simulator                 = LaunchConfiguration('simulator').perform(context).strip().lower()
    mujoco_model              = LaunchConfiguration('mujoco_model').perform(context)
    mujoco_headless           = _bool(LaunchConfiguration('mujoco_headless').perform(context))


    enable_tf_prefix = _bool(LaunchConfiguration('enable_tf_prefix').perform(context))
    tf_prefix = robot_name + '/' if enable_tf_prefix else ''

    enable_moveit   = _bool(LaunchConfiguration('enable_moveit').perform(context))
    enable_teleop   = _bool(LaunchConfiguration('enable_teleop').perform(context))
    enable_moveit_rviz = _bool(LaunchConfiguration('enable_moveit_rviz').perform(context))

    # enable_gz was a second way to pick Gazebo or real hardware; an unknown launch argument is silently ignored,
    # so fail instead of starting something the caller did not ask for
    if 'enable_gz' in context.launch_configurations:
        print("enable_gz was removed: use simulator:=none (real hardware), gz, isaac or mujoco.")
        exit(1)
    if simulator not in ('none', 'gz', 'isaac', 'mujoco'):
        print(f"Unknown simulator '{simulator}'. Use 'none', 'gz', 'isaac' or 'mujoco'.")
        exit(1)
    if simulator == 'mujoco' and not os.path.isfile(mujoco_model):
        print(f"simulator:=mujoco needs mujoco_model:=<scene.xml>; '{mujoco_model}' does not exist.")
        exit(1)
    enable_gz = simulator == 'gz'
    is_sim = simulator in ('gz', 'isaac', 'mujoco')
    # Isaac's controller_manager lives in the robot USD and only appears once the sim plays;
    # the first switch can land before sim time ticks (Isaac 6.2), so give it a longer window
    spawner_timeout = ['--controller-manager-timeout', '120', '--switch-timeout', '30'] if simulator == 'isaac' else []

    # Find Dynamixel Port name from DXL_LOWER_PORT/DXL_UPPER_PORT environment variable
    dxl_sl_port = ''
    if simulator == 'none':
        dxl_sl_port = str(os.environ.get('DXL_SL_PORT'))
        print('Dynamixel SOBIT LIGHT Port : ' + dxl_sl_port)


    robot_description = os.path.join(get_package_share_directory(
        'sobit_light_description'), 
        'robots',
        'sobit_light_robot.urdf.xacro'
    )
    xacro_mappings = {
            'robot_name'                : robot_name,
            'enable_mobile_base'        : 'True' if enable_mobile_base else 'False',
            'enable_head'               : 'True' if enable_head else 'False',
            'enable_arm'                : 'True' if enable_arm else 'False',
            'enable_hand'               : 'True' if enable_hand else 'False',
            'enable_gz'                 : 'True' if enable_gz else 'False',
            'enable_mujoco'             : 'True' if simulator == 'mujoco' else 'False',
            'mujoco_model'              : mujoco_model,
            'mujoco_headless'           : 'true' if mujoco_headless else 'false',
            'enable_front_cam_color' : 'True' if enable_front_cam_color else 'False',
            'enable_back_cam_color'  : 'True' if enable_back_cam_color else 'False',
            'enable_head_cam_color'  : 'True' if enable_head_cam_color else 'False',
            'enable_head_cam_depth'  : 'True' if enable_head_cam_depth else 'False',
            'enable_hand_cam_color'  : 'True' if enable_hand_cam_color else 'False',
            'enable_hand_cam_depth'  : 'True' if enable_hand_cam_depth else 'False',
            'enable_lidar'           : 'True' if enable_lidar else 'False',
            'enable_imu'             : 'True' if enable_imu else 'False',
            'enable_tf_prefix'          : 'True' if enable_tf_prefix else 'False',
            'dxl_sl_port'               : dxl_sl_port,
        }
    robot_description_config = xacro.process_file(robot_description, mappings=xacro_mappings)

    # Simulators keep every module: robot_description gets the disabled ones frozen at their home pose (full
    # TF, so their sensors keep their frames) and only the enabled modules' ros2_control joints; Gazebo spawns
    # the full model with the disabled joints held. Sensors follow their own flags.
    robot_description_xml = robot_description_config.toxml()
    gz_spawn_file = None
    if is_sim:
        from sobits_sim_worlds import sim_launch
        full = xacro.process_file(robot_description, mappings=dict(
            xacro_mappings, **{m: 'True' for m in ('enable_mobile_base', 'enable_head', 'enable_arm', 'enable_hand')}
        )).toxml()
        if simulator == 'gz':
            gz_spawn_file = sim_launch.gz_full_model(full, robot_description_xml)
        robot_description_xml = sim_launch.frozen_description(full, robot_description_xml)

    head_cam_config = os.path.join(get_package_share_directory(
        'sobit_light_bringup'),
        'config',
        'head_cam_param.yaml'
    )

    hand_cam_config = os.path.join(get_package_share_directory(
        'sobit_light_bringup'),
        'config',
        'hand_cam_param.yaml'
    )

    robot_state_publisher_params = [
        {"robot_description": robot_description_xml},
        {"use_sim_time": is_sim},
    ]
    if enable_tf_prefix:
        robot_state_publisher_params.append({"frame_prefix": robot_name + '/'})

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=robot_name,
        parameters=robot_state_publisher_params,
        output="screen",
    )
    
    # gz_controllers.yaml serves every simulator (Isaac ships its own copy in the USD)
    controller_config_name = 'gz_controllers.yaml' if is_sim else 'real_controllers.yaml'
    controller_config = os.path.join(get_package_share_directory(
        'sobit_light_control'),
        'config',
        controller_config_name
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        # name="controller_manager",
        namespace=robot_name,
        parameters=[controller_config],
        remappings=[
            ("controller_manager/robot_description", "robot_description"),
        ],
        output="both",
    )

    if simulator == 'mujoco':
        # Patched controller_manager hosting MuJoCo (+ Simulate window); publishes /clock
        mujoco_plugins_config = (LaunchConfiguration('mujoco_plugins_config').perform(context)
                                 or os.path.join(get_package_share_directory(
                                     'sobit_light_bringup'), 'config', 'mujoco_plugins.yaml'))
        control_node = Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            name="controller_manager",
            namespace=robot_name,
            parameters=[
                controller_config,
                {"use_sim_time": True},
                _mujoco_plugin_params(
                    mujoco_plugins_config,
                    robot_name,
                    {
                        'head_camera':  (enable_head_cam_color or enable_head_cam_depth),
                        'hand_camera':  (enable_hand_cam_color or enable_hand_cam_depth),
                        'camera_front': enable_front_cam_color,
                        'camera_rear':  enable_back_cam_color,
                    },
                    enable_lidar,
                    tf_prefix),
            ],
            remappings=[
                ("controller_manager/robot_description", "robot_description"),
            ],
            output="both",
            on_exit=Shutdown(),
        )

    controllers = []
    nodes = []

    if enable_head:
        head_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            # name='head_position_controller',
            namespace=robot_name,
            arguments=[
                'head_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        controllers.append(head_position_controller)

    if enable_arm:
        arm_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            # name='arm_position_controller',
            namespace=robot_name,
            arguments=[
                'arm_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        controllers.append(arm_position_controller)

    if enable_hand:
        hand_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            # name='hand_position_controller',
            namespace=robot_name,
            arguments=[
                'hand_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        controllers.append(hand_position_controller)
        

    if enable_mobile_base and is_sim:
        wheel_controller_args = [
            'wheel_controller',
            '-c', 'controller_manager', '--activate', *spawner_timeout
        ]
        # diff_drive_controller namespace-prefixes its odom TF frames by default,
        # which only matches the TF tree when the prefix is enabled.
        # Isaac's copy in the USD pins it false, so there it is always set explicitly.
        if not enable_tf_prefix or simulator == 'isaac':
            # Isaac's controller_manager runs on the host, which reaches the source tree (through its
            # ~/colcon_ws symlink, see the Isaac README section) but not install/: realpath() turns the
            # symlink-installed config into its source path.
            override = os.path.realpath(os.path.join(
                get_package_share_directory('sobit_light_bringup'), 'config',
                f'wheel_controller_tf_prefix_{str(enable_tf_prefix).lower()}.yaml'))
            wheel_controller_args += ['--param-file', override]
        wheel_controller = Node(
            package='controller_manager',
            executable='spawner',
            # name='wheel_controller',
            namespace=robot_name,
            arguments=wheel_controller_args,
        )
        controllers.append(wheel_controller)

    gz_spawn_entity_node = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=robot_name,
        arguments=[
            '-file', gz_spawn_file or '',
            '-name', robot_name,
            '-x', robot_coords_x,
            '-y', robot_coords_y,
            '-z', robot_coords_z,
            '-Y', robot_coords_Y,
        ],
        output='screen',
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        # name='joint_state_broadcaster',
        namespace=robot_name,
        arguments=[
            'joint_state_broadcaster',
            '-c', 'controller_manager', *spawner_timeout,
            ],
    )

    delayed_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity_node,
            on_exit=joint_state_broadcaster,
        )
    )

    delayed_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=controllers,
        )
    )

    vel_remap_node = Node(
        package="twist_stamper",
        executable="twist_stamper",
        namespace=robot_name,
        name="vel_remap",
        remappings=[
            ("cmd_vel_in",  f"/{robot_name}/manual_control/cmd_vel"),
            ("cmd_vel_out", f"/{robot_name}/wheel_controller/cmd_vel"),
        ],
        parameters=[{
            'frame_id': f'{tf_prefix}base_footprint',
            'use_sim_time': is_sim,
        }],
    )

    delayed_vel_remap_node = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[vel_remap_node],
        )
    )

    odom_remap_node = Node(
        package="topic_tools",
        executable="relay",
        namespace=robot_name,
        name="odom_remap",
        arguments=[f"/{robot_name}/wheel_controller/odom", f"/{robot_name}/odometry/odometry"]
    )

    delayed_odom_remap_node = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[odom_remap_node],
        )
    )


    action_server_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('sobit_light_library'),
                'launch',
                'action_server.launch.py'
            ])
        ]),
        launch_arguments={
            'robot_name': robot_name,
            'use_sim_time': 'True' if is_sim else 'False',
        }.items(),
    )

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('sobit_light_moveit_config'),
                'launch',
                'move_group.launch.py'
            ])
        ]),
        launch_arguments={
            'robot_name'         : robot_name,
            'use_sim_time'       : 'true' if is_sim else 'false',
            'use_rviz'           : 'true' if enable_moveit_rviz else 'false',
            'enable_teleop'      : 'True' if enable_teleop else 'False',
            # Module switches -> SRDF xacro args.
            'enable_mobile_base' : 'True' if enable_mobile_base else 'False',
            'enable_arm'         : 'True' if enable_arm else 'False',
            'enable_hand'        : 'True' if enable_hand else 'False',
            'enable_head'        : 'True' if enable_head else 'False',
            'enable_tf_prefix'   : 'true' if enable_tf_prefix else 'false',
        }.items(),
    )

    if simulator == 'none':
        # Real cameras: a driver per camera with its color or depth stream enabled (as on sobit_home)
        if (enable_head_cam_color or enable_head_cam_depth):
            rs_head_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('realsense2_camera'),
                        'launch',
                        'rs_launch.py'
                    ])
                ]),
                launch_arguments={
                    'camera_name': 'head_camera',
                    'camera_namespace': robot_name,
                    'tf_prefix': tf_prefix,
                    'config_file': head_cam_config,
                    'log_level': 'error',
                }.items(),
            )
            nodes.append(GroupAction([*realsense_remaps(robot_name, 'head_camera'), rs_head_launch]))

        if (enable_hand_cam_color or enable_hand_cam_depth):
            rs_hand_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('realsense2_camera'),
                        'launch',
                        'rs_launch.py'
                    ])
                ]),
                launch_arguments={
                    'camera_name': 'hand_camera',
                    'camera_namespace': robot_name,
                    'tf_prefix': tf_prefix,
                    'config_file': hand_cam_config,
                    'log_level': 'error',
                }.items(),
            )
            nodes.append(GroupAction([*realsense_remaps(robot_name, 'hand_camera'), rs_hand_launch]))

    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        namespace=robot_name,
        # Only the sensors that are on (their own enable flags; a disabled module keeps its sensors)
        arguments=["/" + robot_name + "/joint_states" + "@sensor_msgs/msg/JointState" + "[gz.msgs.Model"]
                  + [f"/{robot_name}/{topic}@sensor_msgs/msg/{kind}[gz.msgs.{gz_kind}"
                     for on, topics in ((enable_front_cam_color, ('base_front_camera/camera_info', 'base_front_camera/color')),
                                        (enable_back_cam_color, ('base_back_camera/camera_info', 'base_back_camera/color')),
                                        (enable_head_cam_color, ('head_camera/camera_info', 'head_camera/color')),
                                        (enable_hand_cam_color, ('hand_camera/camera_info', 'hand_camera/color')),
                                        (enable_lidar, ('lidar/scan', 'lidar/scan/points')),
                                        (enable_imu, ('imu',)))
                     if on
                     for topic in topics
                     for kind, gz_kind in [{'camera_info': ('CameraInfo', 'CameraInfo'), 'color': ('Image', 'Image'),
                                            'scan': ('LaserScan', 'LaserScan'), 'points': ('PointCloud2', 'PointCloudPacked'),
                                            'imu': ('Imu', 'IMU')}[topic.rsplit('/', 1)[-1]]]],
        remappings=[
                    ("/" + robot_name + "/head_camera/camera_info", "/" + robot_name + "/head_camera/color/camera_info"),
                    ("/" + robot_name + "/head_camera/color", "/" + robot_name + "/head_camera/color/image_raw"),
                    ("/" + robot_name + "/hand_camera/camera_info", "/" + robot_name + "/hand_camera/color/camera_info"),
                    ("/" + robot_name + "/hand_camera/color", "/" + robot_name + "/hand_camera/color/image_raw"),
                    ("/" + robot_name + "/base_front_camera/camera_info", "/" + robot_name + "/front_camera/camera_info"),
                    ("/" + robot_name + "/base_front_camera/color", "/" + robot_name + "/front_camera/image_raw"),
                    ("/" + robot_name + "/base_back_camera/camera_info", "/" + robot_name + "/back_camera/camera_info"),
                    ("/" + robot_name + "/base_back_camera/color", "/" + robot_name + "/back_camera/image_raw"),
                ],
        parameters=[{
            'use_sim_time': is_sim,
            f'qos_overrides./{robot_name}/head_camera/color/image_raw.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/head_camera/color/image_raw.publisher.depth': 1,
            f'qos_overrides./{robot_name}/hand_camera/color/image_raw.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/hand_camera/color/image_raw.publisher.depth': 1,
            f'qos_overrides./{robot_name}/front_camera/image_raw.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/front_camera/image_raw.publisher.depth': 1,
            f'qos_overrides./{robot_name}/back_camera/image_raw.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/back_camera/image_raw.publisher.depth': 1,
        }],
        output='screen'
    )

    depth_cams = [('head_camera', enable_head_cam_depth), ('hand_camera', enable_hand_cam_depth)]

    # Depth gets its own bridge, stamped with the optical frame, and a ROS-side
    # point cloud, so the topics match the real RealSense driver's layout.
    gz_bridge_depth_nodes = {cam: Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'parameter_bridge_{cam}_depth',
        namespace=robot_name,
        arguments=[
            f"/{robot_name}/{cam}/depth" + "@sensor_msgs/msg/Image" + "[gz.msgs.Image",
            f"/{robot_name}/{cam}/camera_info" + "@sensor_msgs/msg/CameraInfo" + "[gz.msgs.CameraInfo",
        ],
        remappings=[
            (f"/{robot_name}/{cam}/depth", f"/{robot_name}/{cam}/depth/image_float"),
            (f"/{robot_name}/{cam}/camera_info", f"/{robot_name}/{cam}/depth/camera_info"),
        ],
        parameters=[{
            'use_sim_time': True,
            'override_frame_id': f'{tf_prefix}{cam}_depth_optical_frame',
            f'qos_overrides./{robot_name}/{cam}/depth/image_float.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/{cam}/depth/image_float.publisher.depth': 1,
            f'qos_overrides./{robot_name}/{cam}/depth/camera_info.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/{cam}/depth/camera_info.publisher.depth': 1,
        }],
        output='screen'
    ) for cam, _ in depth_cams}

    point_cloud_nodes = {cam: Node(
        package='depth_image_proc',
        executable='point_cloud_xyz_node',
        name=f'{cam}_point_cloud_xyz',
        namespace=robot_name,
        parameters=[{
            'use_sim_time': True,
            f'qos_overrides./{robot_name}/{cam}/depth/image_raw.subscription.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/{cam}/depth/camera_info.subscription.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/{cam}/depth/points.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/{cam}/depth/points.publisher.depth': 1,
        }],
        remappings=[
            ('image_rect',  f'/{robot_name}/{cam}/depth/image_raw'),
            ('camera_info', f'/{robot_name}/{cam}/depth/camera_info'),
            ('points',      f'/{robot_name}/{cam}/depth/points'),
        ],
        output='screen'
    ) for cam, _ in depth_cams}

    # Every simulator renders 32FC1 depth in metres on depth/image_float; sobits_sim_worlds' sim_depth_to_mm
    # republishes it on depth/image_raw as the real RealSense driver publishes it, 16UC1 mm with 0 outside the
    # camera's range (the simulators cannot clip depth per camera without clipping colour too), for the point cloud
    # and compressedDepth (its own image_transport publisher; lossless PNG for 16UC1).
    depth_ranges = _descriptor_depth_ranges('sobit_light') if is_sim else {}
    sim_depth_converters = {cam: Node(
        package='sobits_sim_worlds',
        executable='sim_depth_to_mm_node',
        name=f'{cam}_depth_to_mm',
        namespace=robot_name,
        remappings=[
            ('depth_float', f'/{robot_name}/{cam}/depth/image_float'),
            ('depth',       f'/{robot_name}/{cam}/depth/image_raw'),
        ],
        parameters=[{
            'use_sim_time': True,
            'min_m': float(depth_ranges[cam][0]),
            'max_m': float(depth_ranges[cam][1]),
        }],
        output='log'
    ) for cam, _ in depth_cams} if is_sim else {}

    # MuJoCo's CameraPlugin has one camera_info (color); depth_image_proc needs depth/camera_info
    mujoco_depth_info_relays = {cam: Node(
        package='topic_tools',
        executable='relay',
        name=f'{cam}_depth_info_relay',
        namespace=robot_name,
        parameters=[{
            'use_sim_time': True,
            'input_topic':  f'/{robot_name}/{cam}/color/camera_info',
            'output_topic': f'/{robot_name}/{cam}/depth/camera_info',
        }],
        output='log',
    ) for cam, _ in depth_cams}

    # Depth on the colour pixel grid as <cam>/aligned_depth_to_color, the name the real RealSense driver gives it
    # (align_depth.enable), for consumers that look depth up at a colour pixel; as on SOBIT HOME and SOBIT PRO.
    aligned_cams = [cam for cam, color_on, depth_on in (('head_camera', enable_head_cam_color, enable_head_cam_depth),
                                                        ('hand_camera', enable_hand_cam_color, enable_hand_cam_depth))
                    if color_on and depth_on]

    # Gazebo renders depth from its own sensor (the D435's depth imager sits 15 mm from the colour one): a
    # depth_image_proc register node reprojects it with TF depth -> colour, stamped like the colour image.
    def gz_aligned_depth_node(cam):
        c = f'/{robot_name}/{cam}/'
        return Node(
            package='depth_image_proc',
            executable='register_node',
            name=f'{cam}_depth_register',
            namespace=robot_name,
            parameters=[{
                'use_sim_time': True,
                'use_rgb_timestamp': True,
                f'qos_overrides.{c}depth/image_raw.subscription.reliability': 'best_effort',
                f'qos_overrides.{c}depth/camera_info.subscription.reliability': 'best_effort',
                f'qos_overrides.{c}color/camera_info.subscription.reliability': 'best_effort',
                f'qos_overrides.{c}aligned_depth_to_color/image_raw.publisher.reliability': 'best_effort',
                f'qos_overrides.{c}aligned_depth_to_color/image_raw.publisher.depth': 5,
                f'qos_overrides.{c}aligned_depth_to_color/image_raw/compressedDepth.publisher.reliability': 'best_effort',
                f'qos_overrides.{c}aligned_depth_to_color/image_raw/compressedDepth.publisher.depth': 5,
            }],
            remappings=[
                ('depth/image_rect',             c + 'depth/image_raw'),
                ('depth/camera_info',            c + 'depth/camera_info'),
                ('rgb/camera_info',              c + 'color/camera_info'),
                ('depth_registered/image_rect',  c + 'aligned_depth_to_color/image_raw'),
                ('depth_registered/camera_info', c + 'aligned_depth_to_color/camera_info'),
            ],
            output='log',
        )

    # Isaac Sim and MuJoCo render depth from the colour camera, so their depth is already on the colour pixel grid
    # (and carries the colour frame): a second sim_depth_to_mm on the float render publishes it as the aligned topic
    # (16UC1 mm, 0 outside the range, with its own compressedDepth like the register node's), and a relay gives it
    # the colour camera_info.
    def rendered_aligned_depth_nodes(cam):
        c = f'/{robot_name}/{cam}/'
        return [
            Node(
                package='sobits_sim_worlds',
                executable='sim_depth_to_mm_node',
                name=f'{cam}_aligned_depth_to_mm',
                namespace=robot_name,
                remappings=[
                    ('depth_float', c + 'depth/image_float'),
                    ('depth',       c + 'aligned_depth_to_color/image_raw'),
                ],
                parameters=[{
                    'use_sim_time': True,
                    'min_m': float(depth_ranges[cam][0]),
                    'max_m': float(depth_ranges[cam][1]),
                }],
                output='log',
            ),
            Node(
                package='topic_tools',
                executable='relay',
                name=f'{cam}_aligned_depth_info_relay',
                namespace=robot_name,
                parameters=[{
                    'use_sim_time': True,
                    'input_topic':  c + 'color/camera_info',
                    'output_topic': c + 'aligned_depth_to_color/camera_info',
                }],
                output='log',
            ),
        ]

    # Republish raw sim images as compressed for each camera
    # Base cameras have no /color/ segment in their topic, unlike head/hand.
    color_compressed_nodes = []
    for cam, enabled, in_topic in [
        ('head_camera', enable_head_cam_color, f'/{robot_name}/head_camera/color/image_raw'),
        ('hand_camera', enable_hand_cam_color, f'/{robot_name}/hand_camera/color/image_raw'),
        ('front_camera', enable_front_cam_color, f'/{robot_name}/front_camera/image_raw'),
        ('back_camera', enable_back_cam_color, f'/{robot_name}/back_camera/image_raw'),
    ]:
        if enabled:
            out_topic = f'{in_topic}/compressed'
            color_compressed_nodes.append(Node(
                package='image_transport',
                executable='republish',
                name=f'{cam}_compressed_republisher',
                namespace=robot_name,
                remappings=[
                    ('in',             in_topic),
                    ('out/compressed', out_topic),
                ],
                parameters=[{
                    'in_transport': 'raw',
                    'out_transport': 'compressed',
                    'use_sim_time': True,
                    f'qos_overrides.{in_topic}.subscription.reliability': 'best_effort',
                    f'qos_overrides.{out_topic}.publisher.reliability': 'best_effort',
                }],
                output='log',
            ))

    if simulator == 'gz':
        nodes.append(gz_bridge_node)
        nodes.append(gz_spawn_entity_node)
        nodes.append(delayed_joint_state_broadcaster)
        nodes.append(delayed_vel_remap_node)
        nodes.append(delayed_odom_remap_node)
        nodes.append(delayed_controllers)

        for cam, enabled in depth_cams:
            if enabled:
                nodes += [gz_bridge_depth_nodes[cam], point_cloud_nodes[cam], sim_depth_converters[cam]]
        nodes += [gz_aligned_depth_node(cam) for cam in aligned_cams]
        nodes += color_compressed_nodes
    elif simulator == 'isaac':
        # The robot USD's OmniGraphs publish cameras (H.264 included), depth points, the lidar, /clock
        # and host controller_manager; spawners start directly and wait for it to appear after play.
        nodes.append(joint_state_broadcaster)
        nodes.append(delayed_vel_remap_node)
        nodes.append(delayed_odom_remap_node)
        nodes.append(delayed_controllers)
        for cam, enabled in depth_cams:
            if enabled:
                nodes.append(sim_depth_converters[cam])
        for cam in aligned_cams:
            nodes += rendered_aligned_depth_nodes(cam)
    elif simulator == 'mujoco':
        # Serialize startup so control_node doesn't race robot_state_publisher
        # for 'robot_description' and spawners don't pile up.
        nodes.append(RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=robot_state_publisher_node,
                on_start=[control_node],
            )
        ))
        nodes.append(RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=control_node,
                on_start=[joint_state_broadcaster],
            )
        ))
        nodes.append(delayed_vel_remap_node)
        nodes.append(delayed_odom_remap_node)
        nodes.append(delayed_controllers)
        # MuJoCo publishes float depth only: 16UC1 depth, points and compressedDepth come from the ROS side
        for cam, enabled in depth_cams:
            if enabled:
                nodes += [mujoco_depth_info_relays[cam], point_cloud_nodes[cam], sim_depth_converters[cam]]
        for cam in aligned_cams:
            nodes += rendered_aligned_depth_nodes(cam)
        nodes += color_compressed_nodes
    else:
        nodes.append(joint_state_broadcaster)
        nodes.append(control_node)
        nodes.extend(controllers)

    nodes.append(robot_state_publisher_node)
    nodes.append(action_server_launch)

    if enable_moveit:
        nodes.append(moveit_launch)


    return nodes
