<a name="readme-top"></a>

[JA](README.md) | [EN](README_en.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

# SOBIT LIGHT

<!-- TABLE OF CONTENTS -->
<details>
  <summary>Table of Contents</summary>
  <ol>
    <li>
      <a href="#introduction">Introduction</a>
    </li>
    <li>
      <a href="#getting-started">Getting Started</a>
      <ul>
        <li><a href="#prerequisites">Prerequisites</a></li>
        <li><a href="#installation">Installation</a></li>
      </ul>
    </li>
    <li>
    　<a href="#launch-and-usage">Launch and Usage</a>
      <ul>
        <li><a href="#teleoperation-remote-control">Teleoperation (Remote Control)</a></li>
        <li><a href="#visualization-on-rviz2">Visualization on RViz2</a></li>
        <li><a href="#one-entry-point-sim_minimal">One entry point: sim_minimal</a></li>
        <li><a href="#run-on-gazebo-sim">Run on Gazebo Sim</a></li>
        <li><a href="#run-on-isaac-sim">Run on Isaac Sim</a></li>
        <li><a href="#run-on-mujoco">Run on MuJoCo</a></li>
      </ul>
    </li>
    <li>
    　<a href="#software">Software</a>
      <ul>
        <li><a href="#joint-controller">Joint Controller</a></li>
        <li><a href="#wheel-controller">Wheel Controller</a></li>
      </ul>
    </li>
    <li>
    　<a href="#hardware">Hardware</a>
      <ul>
        <li><a href="#how-to-download-3d-parts">How to download 3D Parts</a></li>
        <li><a href="#electronic-circuit-diagram">Electronic circuit Diagram</a></li>
        <!-- <li><a href="#robot-assembly">Robot Assembly</a></li> -->
        <li><a href="#features">Features</a></li>
        <li><a href="#bill-of-materials-bom">Bill of Materials (BOM)</a></li>
      </ul>
    </li>
    <li><a href="#milestone">Milestone</a></li>
    <!-- <li><a href="#contributing">Contributing</a></li> -->
    <!-- <li><a href="#license">License</a></li> -->
    <li><a href="#references">References</a></li>
  </ol>
</details>



<!-- INTRODUCTION -->
## Introduction

![SOBIT LIGHT](sobit_light/docs/img/sobit_light.png)

This is a library to operate the [Kachaka](https://kachaka.life/home/)-integrated mobile manipulator (SOBIT LIGHT) developed by SOBITS.

> [!CAUTION]
> If you have no previous experience controlling this robot, please have a senior colleague accompany you while you want to use this robot.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<!-- GETTING STARTED -->
## Getting Started

This section describes how to set up this repository (**jazzy-devel branch**).

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Prerequisites

First, please set up the following environment before proceeding to the next installation stage.

| System  | Version |
| --- | --- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS    | Jazzy Jalisco |
| Python | 3.12 |
| Docker | latest |

> [!NOTE]
> If you need to install `Ubuntu` or `ROS`, please check our [SOBITS Manual](https://github.com/TeamSOBITS/sobits_manual#%E9%96%8B%E7%99%BA%E7%92%B0%E5%A2%83%E3%81%AB%E3%81%A4%E3%81%84%E3%81%A6).

> [!IMPORTANT]
> On Ubuntu 24.04, `pip install` may fail with `externally-managed-environment` (PEP 668), depending on your environment.
> `install.sh` installs the ROS dependencies with rosdep (apt); only `transforms3d`, which apt does not provide, it installs with `pip install --break-system-packages`.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Installation

**Development environment (local or Docker) where you will use SOBIT LIGHT:**
1. Go to the `src` folder of ROS.
    ```sh
    cd ~/colcon_ws/src/
    ```

2. Clone this repository (**jazzy-devel branch**).
    ```sh
    git clone -b jazzy-devel https://github.com/TeamSOBITS/sobit_light
    ```

3. Navigate into the repository.
    ```sh
    cd sobit_light/
    ```

4. Install the dependent packages (clones the SOBITS repositories, then installs all ROS dependencies declared in the `package.xml` files via `rosdep`).
    ```sh
    bash install.sh
    ```

5. Compile the package.
    ```sh
    cd ~/colcon_ws/
    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install
    source ~/colcon_ws/install/setup.bash
    ```

**Local Environment Setup (Kachaka ROS Bridge):**
1. Clone the Kachaka API
    ```sh
    cd ~/
    git clone https://github.com/TeamSOBITS/kachaka-api
    ```

2. Build the latest Docker Image.
    ```sh
    cd kachaka-api/
    docker buildx build -t kachaka-api --target kachaka-grpc-ros2-bridge -f Dockerfile.ros2 . --build-arg BASE_ARCH=x86_64 --load
    ```

3. Let's configure `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`. In this case, we will set it to `10` as an example．
    ```sh
    echo 'export ROS_DOMAIN_ID=10' >> ~/.bashrc
    echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
    source ~/.bashrc
    ```

> [!IMPORTANT]
> `ROS_DOMAIN_ID` must match with Local Environment and Development Environment to allow data communication within the Kachaka and the computer.

4. Check the Kachaka IP address.
    1. Ask the Kachaka directly, “ねぇカチャカ，IPアドレスを教えて (nee kachaka, IP address wo oshiete)”.\
    Then, IP address is read out from Kachaka,
    2. or check it out from the Kachaka App.\
    Open the `Settings` tab in the Kachaka app, tap on `App Information` in the `Settings & Information` category, and check the `IP Address` field in the `Kachaka` category.

5. Set up an alias to facilitate the connection with Kachaka and ROS Bridge.
    ```sh
    echo 'alias kachaka="bash ~/kachaka-api/tools/ros2_bridge/start_bridge.sh"' >> ~/.bashrc
    source ~/.bashrc
    ```

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<!-- LAUNCH AND USAGE EXAMPLES -->
## Launch and Usage

1. Bring up the ROS Bridge to connect Kachaka in your **local environment**.
    ```sh
    kachaka <Kachaka IP> sobit_light no yes
    ```

> [!NOTE]
> By writing `sobit_light`, you are setting the `namespace` of the robot. Additionally, `no` stops Kachaka from publishing its own robot_description. For more details, please refer to [Starting ros2_bridge using Docker](https://github.com/TeamSOBITS/kachaka-api/blob/jazzy-devel/docs/ROS2.md#%E3%83%96%E3%83%AA%E3%83%83%E3%82%B8%E3%81%AE%E8%B5%B7%E5%8B%95).\
> If you perform navigation on your own PC without relying on the Kachaka API—that is, when navigating SOBIT LIGHT using the SOBITS Navigation Stack—change the final `yes` to `no`. Switching this setting eliminates the Kachaka-side map, creating a TF structure that does not conflict with the PC's map. For details on this approach, refer to [How to Run emcl2 on Kachaka](https://zenn.dev/ame_b/articles/da4636a0a8048f).

> [!WARNING]
> Please note that the Kachaka IP might change eventually.

2. Execute the launch file [real_minimal.launch.py](sobit_light_bringup/launch/real_minimal.launch.py) in your **development environment**.
    ```sh
    ros2 launch sobit_light_bringup real_minimal.launch.py
    ```
    SOBIT LIGHT units carry either a RealSense D435 or a D415 head camera. On a D415 unit add `head_cam_type:=d415` (default `d435`; it changes the camera body and lens frame offsets in the URDF, the frame names and topics stay the same). `sim_minimal.launch.py`, `robot.launch.py`, `display.launch.py` and `move_group.launch.py` take the same argument (the Isaac Sim and MuJoCo robot USD / MJCF are exported with `urdf.args.head_cam_type` of the descriptor `sobit_light.robot.yaml`). The real driver opens the camera with the `serial_no` in [head_cam_param.yaml](sobit_light_bringup/config/head_cam_param.yaml), so set it to the unit's head camera.

If you did not succeed in connecting to Kachaka, check the following points:
- Ensure the emergency stop button is not pressed.
- Verify the battery is sufficiently charged.
- Confirm the USB hub is connected to the computer.
- Check the Dynamixel port: `DXL_SL_PORT`, which `install.sh` writes to `~/.bashrc` (the `/dev/ttyUSB*` of the U2D2 under `/dev/serial/by-id/`), must point at the Dynamixel dongle.
- Ensure the Kachaka IP is correct.
- Verify that the `ROS_DOMAIN_ID` is the same on both the Kachaka and the development environment.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Teleoperation (Remote Control)

1. Checking the ROS package for using the controller

```sh
dpkg -l | grep ros-jazzy-joy-linux
```

2. Connect the PC and DualShock via Bluetooth.
    - Connection Method
    1. Press and hold the DualShock HOME button and SHARE button simultaneously until the blue light starts flashing.
    2. Turn on Bluetooth and select "Wireless Controller".
    3. When the flashing stops and the blue light stays on, the connection is complete.

3. After launching SOBIT LIGHT’s [real_minimal.launch.py](sobit_light_bringup/launch/real_minimal.launch.py) with `enable_teleop:=true` (`ros2 launch sobit_light_bringup real_minimal.launch.py enable_teleop:=true`), start the teleoperation launch.

```sh
ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=sobit_light device:=ps4
```

> [!NOTE]
> `install.sh` does not clone [sobits_teleop](https://github.com/TeamSOBITS/sobits_teleop); clone it (`jazzy-devel` branch) into the workspace `src` and build it to use teleoperation.

<details>
<summary>DualShock Buttons and Operation Methods</summary>

The joint movements for each operation are as follows ([config/sobit_light/ps4.yaml of sobits_teleop](https://github.com/TeamSOBITS/sobits_teleop/blob/jazzy-devel/config/sobit_light/ps4.yaml)).

#### Manipulator Section (Manipulator Control)

| Operation | X-axis Joint | Y-axis Joint |
| :---: | --- | --- |
| △ + L-stick | head_yaw_joint | head_pitch_joint |
| ○ + L-stick | arm_shoulder_roll_joint | arm_shoulder_pitch_joint |
| ✕ + L-stick | arm_forearm_roll_joint | arm_elbow_pitch_joint |
| □ + L-stick | arm_wrist_roll_joint | arm_wrist_pitch_joint |
| R-stick (X-axis) | hand_joint (right closes) | |
>In addition, holding [L2] increases the joint speed.

| Operation | Action |
| :---: | --- |
| SHARE + △ | `initial_pose` |
| SHARE + ○ | `shutdown_pose` |
| SHARE + ✕ | `detecting_pose` |
| SHARE + □ | `initial_moving_pose` |

#### Kachaka Base Control

| Operation | X-axis | Y-axis |
| :---: | --- | --- |
| R1 + L-stick | Rotate | Forward / Backward |

>Holding [R2] together with R1 increases the base speed.
</details>

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Visualization on RViz2

As a preliminary step to running the actual machine, SOBIT LIGHT can be visualized on RViz to display the robot's configuration.

```sh
ros2 launch sobit_light_description display.launch.py
```

If it works correctly, RViz will be displayed as follows.
![SOBIT LIGHT Display with RViz](sobit_light/docs/img/sobit_light_rviz.png)

The Rerun visualization bridge lives at https://github.com/TeamSOBITS/sobits_viz.
Launch it with `ros2 launch sobits_viz_rerun rerun.launch.py robot_name:=sobit_light use_sim_time:=true` (or `enable_viz:=rerun` on `sim_minimal` / `real_minimal`).

<p align="right">(<a href="#readme-top">back to top</a>)</p>

### One entry point: sim_minimal

[sim_minimal.launch.py](sobit_light_bringup/launch/sim_minimal.launch.py) starts any of the three simulators below with one command. `simulator:=gz|isaac|mujoco` (default `gz`) picks that simulator's setup in `sobits_sim_worlds.sim_launch`; the other arguments are the union of the simulators' arguments, and one left empty takes the chosen simulator's default (`--show-args` lists them all). The arguments every SOBITS robot shares (world, spawn pose, `enable_viz`, ...) come from `sobits_sim_worlds.sim_launch` and have the same names and defaults as on SOBIT HOME and SOBIT PRO; every simulator defaults to `world_model:=rcjo2026_arena`.

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=mujoco world_model:=rcjo2025_arena
```

<p align="right">(<a href="#readme-top">back to top</a>)</p>

### Run on Gazebo Sim

SOBIT LIGHT has a simulation environment with Gazebo Harmonic, allowing you to verify operations even without the actual machine.

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py
```

At present, the following virtual environments are available.

| World Name   | Description |
| ------------ | ----------- |
| `empty`        | Spawns an environment without furniture or obstacles (SOBIT LIGHT's own physics settings). |
| `wrs`          | Spawns the Tidy Up environment used in WRS2020. |
| `small_house`  | Spawns a small house layout developed by AWS. |
| `precomp2025_arena` | Spawns the 2025 pre-competition arena world. |
| `rcjo2025_arena` | Spawns the RCJ Open 2025 arena world. |
| `rcjo2026_arena` | Spawns the RCJ Open 2026 arena world (default). |
| `rcw2026_arena` | Spawns the RoboCup 2026 arena world, with hinged doors. |

More layouts (`rcw2026_hri`, ...) are in `config/worlds/` of [sobits_sim_worlds](https://github.com/TeamSOBITS/sobits_sim_worlds).

Choose the environment with the `world_model` launch argument (or an absolute path to a world file); `world_closed:=true` loads the closed arena (2.5 m walls, ceiling and room lights). The worlds are loaded through [sobits_sim_worlds](https://github.com/TeamSOBITS/sobits_sim_worlds), which also sets the Gazebo model path.

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py world_model:=rcw2026_arena world_closed:=true
```

If it works correctly, the following Gazebo screen will be displayed.
![SOBIT LIGHT Gazebo Harmonic](sobit_light/docs/img/sobit_light_gz_sim.png)

> [!TIP]
> Since it is equipped with sensors similar to the actual machine, the processing may become heavy depending on the computer. Switch off the sensors you do not need with launch arguments (all default to `true`): `enable_front_cam_color`, `enable_back_cam_color`, `enable_head_cam_color`, `enable_head_cam_depth`, `enable_hand_cam_color`, `enable_hand_cam_depth`, `enable_lidar`, `enable_imu` (Gazebo only).

```sh
ros2 launch sobit_light_bringup sim_minimal.launch.py enable_front_cam_color:=false enable_back_cam_color:=false
```

Additionally, multiple SOBIT LIGHTs can be spawned in the same simulation environment. To do so, start each further robot into the running world with [robot.launch.py](sobit_light_bringup/launch/robot.launch.py) `simulator:=gz` (one per robot).

Please, make sure that each `robot_name` have different values among robots.
Moreover, you can change the spawining coordinates of the robot in `robot_coords_x`, `robot_coords_y` and `robot_coords_z`.

Here is an example.
```python
...
# Launch Robot No. 1
IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        PathJoinSubstitution([
            FindPackageShare('sobit_light_bringup'),
            'launch',
            'robot.launch.py'
        ])
    ]),
    launch_arguments={
        'robot_name': 'sobit_light_1',
        'simulator': 'gz',
        'robot_coords_x': '0', # x 
        'robot_coords_y': '0', # y
        'robot_coords_Y': '0', # yaw
        ...
    }.items()
),
# Launch Robot No. 2
IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        PathJoinSubstitution([
            FindPackageShare('sobit_light_bringup'),
            'launch',
            'robot.launch.py'
        ])
    ]),
    launch_arguments={
        'robot_name': 'sobit_light_2',
        'simulator': 'gz',
        'robot_coords_x': '0', # x 
        'robot_coords_y': '2', # y
        'robot_coords_Y': '0', # yaw
        ...
    }.items()
),
...
```

<p align="right">(<a href="#readme-top">back to top</a>)</p>

### Run on Isaac Sim

Isaac Sim 6.1 can be used instead of Gazebo. It runs on the host and is started by hand; the container drives it through services.
The host setup (Isaac install, assets, the `~/colcon_ws` link) is described in the [sobits_sim_worlds README](https://github.com/TeamSOBITS/sobits_sim_worlds#isaac-sim).

1. On the host, start the runner and leave it running:
    ```sh
    ~/colcon_ws/src/urdf2usd_ros/scripts/isaac_sim.sh
    ```
2. In the container, launch the robot. The launch loads the world, spawns the robot and starts the ROS stack:
    ```sh
    ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=isaac world_model:=rcjo2025_arena
    ```

Ctrl-C on the launch leaves Isaac running (and playing). Launching again reloads the world and respawns the robot; `spawn_only:=true` skips the reload for a world opened by hand in the GUI.

[sim_minimal.launch.py](sobit_light_bringup/launch/sim_minimal.launch.py) `simulator:=isaac` takes the module/sensor flags of the Gazebo launch (except `enable_imu`) plus the following. A sensor flag set to `false` also switches that sensor off inside Isaac (its graph is deactivated before the spawn); a module flag only drops the ROS-side controller.

| Argument | Default | Description |
| --- | --- | --- |
| `world_model` | `rcjo2026_arena` | World to load (`<asset_root>/usd/<name>.usda`), or an absolute path to a USD file. |
| `world_closed` | `false` | Load the `_closed` variant (walls, ceiling and room lights). |
| `asset_root` | (empty) | Asset directory. Empty uses `SOBITS_SIM_ASSET_ROOT`, else the `export/` directory of sobits_sim_worlds. |
| `robot_usd` | (empty) | Robot USD. Empty uses `<asset_root>/usd/robots/sobit_light/sobit_light.usd`. |
| `spawn_only` | `false` | Do not load the world; use the one already open in the Isaac GUI. |
| `wait_timeout` | `120` | Seconds to wait for the runner's services. |

`robot.launch.py` takes a `simulator` argument (`none`, `gz`, `isaac` or `mujoco`; default `none`, the real robot, as on SOBIT HOME and SOBIT PRO; the old `enable_gz` argument is gone and stops the launch if passed). With `isaac` the spawners wait up to 120 s for the `controller_manager` inside the robot USD; Isaac publishes the cameras (colour `compressed` is H.264), depth points, the lidar and `/clock` itself, so only the depth converters (16UC1, with `compressedDepth`), the cmd_vel/odometry relays, the action servers and MoveIt run on the ROS side.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

### Run on MuJoCo

MuJoCo runs inside the container through the SOBITS fork of [mujoco_ros2_control](https://github.com/TeamSOBITS/mujoco_ros2_control) (branch `main`, cloned by the sobits_sim_worlds `install.sh` and built from source: the `ros-jazzy-mujoco-ros2-control` release has no `mujoco_sim_server`); the host needs nothing.
World first, robot later: `mujoco_sim_server` (sobits_sim_worlds `sim_world.launch.py`) loads the world, steps the physics, publishes `/clock` and serves `simulation_interfaces` under `/mujoco_sim_server`; `robot.launch.py simulator:=mujoco` spawns the robot MJCF into it, runs its own `controller_manager` and deletes the robot again when it stops. There is no Simulate window: watch through the robot's cameras or a viewer (`enable_viz`).

```sh
# World and robot together
ros2 launch sobit_light_bringup sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena

# World first, the robot later (it can be stopped and started again in the same world)
ros2 launch sobits_sim_worlds sim_world.launch.py simulator:=mujoco world:=rcw2026_arena
ros2 launch sobit_light_bringup robot.launch.py simulator:=mujoco mujoco_robot:=<asset_root>/mjcf/robots/sobit_light/sobit_light.xml
```

`sim_minimal` starts `sim_world.launch.py` with the world (`<asset_root>/mjcf/<world>[_closed]/`) and `robot.launch.py` with the robot MJCF (`<asset_root>/mjcf/robots/sobit_light/sobit_light.xml`) at the spawn pose.

[sim_minimal.launch.py](sobit_light_bringup/launch/sim_minimal.launch.py) `simulator:=mujoco` takes the arguments of the Gazebo launch (spawn pose, module/sensor flags except `enable_imu`, `enable_viz`), plus `world_model` (default `rcjo2026_arena`, or an absolute MJCF path), `world_closed`, `asset_root` (as for Isaac), `robot_mjcf` (empty: `<asset_root>/mjcf/robots/sobit_light/sobit_light.xml`) and `mujoco_plugins_config` (empty: [mujoco_plugins.yaml](sobit_light_bringup/config/mujoco_plugins.yaml)).

The URDF switches the `ros2_control` block to `SimEntitySystem` (`simulator:=mujoco`), which exchanges joint states and position / velocity commands with the spawned robot in the server; its joints drive the MJCF actuators of the same name and `wheel_controller` drives the base as in Gazebo. Before the spawn, the camera and lidar topics and frames of [mujoco_plugins.yaml](sobit_light_bringup/config/mujoco_plugins.yaml) are set on the server; a disabled stream gets no topic and a camera with both streams off is not rendered (`policy: disabled`), `enable_lidar:=false` keeps the lidar off ROS, and every camera renders at the world's `camera_rate` (`sim_world.launch.py`).

**Known differences**:

- No IMU: MuJoCo publishes no `imu` topic.
- `mujoco/ground_truth` (`nav_msgs/Odometry`, frame `world`, child the free base body `base_link`): its pose and twist (in the child frame) straight from the physics, next to the wheel odometry.
- `<cam>/depth/image_raw` is `16UC1` millimetres like the real driver, framed in `<cam>_color_optical_frame` (one MuJoCo camera renders colour and depth): MuJoCo renders `32FC1` metres on `depth/image_float` and `sim_depth_to_mm` (`sobits_sim_worlds`) republishes it with 0 outside the camera's depth range as the real camera gives (`range_m` of the descriptor; Gazebo and Isaac do the same), so `compressedDepth` is lossless; `<cam>/depth/camera_info` is relayed from the colour one, and `depth/points` comes from `depth_image_proc` as in Gazebo.
- `<cam>/aligned_depth_to_color/image_raw` (+ `camera_info`, `compressedDepth`) is depth on the colour pixel grid, stamped like `<cam>/color/image_raw`, as the real RealSense driver publishes it (`align_depth.enable`) and as on SOBIT HOME and SOBIT PRO: in Gazebo a `depth_image_proc` register node reprojects the depth sensor (15 mm from the colour one on both the D435 and the D415), in Isaac Sim and MuJoCo depth already renders from the colour camera, so a second `sim_depth_to_mm` publishes it under this name. Use it when looking up depth at a colour pixel.
- The lidar is a `mujoco.plugin.lidar` sensor exported from the Gazebo lidar geometry (640 rays, ±2.487 rad, 0.1-10 m, 10 Hz); misses are `-1`.
- The hand camera renders 848×480 like the real D405; Gazebo and Isaac publish it at 5 Hz, MuJoCo renders every camera at the world's `camera_rate`.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


## Software

<details>
<summary>Summary of information on SOBIT LIGHT and related software</summary>


### Joint Controller

This is a summary of information for moving the joints (pan-tilt mechanism and manipulator) of SOBIT LIGHT.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


#### Movement Methods

1. `move_to_pose` : Move it to a predetermined pose.
    ```yaml
    # MoveToPose.action
    # Goal
    string pose_name                                # Target pose name
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    string[] current_joint_names                    # Currently moving joint name(s)
    float32[] current_joint_rad                     # Currently moving joint position(s)
    # float32[] current_joint_vel                   # Currently moving joint velocity(s)
    builtin_interfaces/Duration move_time           # Elapsed time length
    ```

> [!NOTE]
> Existing poses can be found in [pose_list.yaml](sobit_light_library/config/pose_list.yaml). Please refer to [How to set new poses](#how-to-set-new-poses) for how to create a new pose.

2. `move_joint` : Moves any joint to an arbitrary angle.
    ```yaml
    # MoveJoint.action
    # Goal
    string[] target_joint_names                     # Target joint name(s)
    float64[] target_joint_rad                      # Target joint position(s)
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    string[] current_joint_names                    # Currently moving joint name(s)
    float32[] current_joint_rad                     # Currently moving joint position(s)
    # float32[] current_joint_vel                   # Currently moving joint velocity(s)
    builtin_interfaces/Duration move_time           # Elapsed time length
    ```

> [!NOTE]
> Please check the previously defined joint names in the [Joints Name](#joints-name) section.
 
3. `get_hand_to_coord` (service) : Checks how to move the hand to the given xyz coordinates.
    ```yaml
    # GetHandToTargetCoord.srv
    # Request
    geometry_msgs/TransformStamped target_coord     # Target coordinates

    ---
    # Result
    geometry_msgs/Pose move_pose                    # Moving pose for grasping
    string[] target_joint_names                     # List of joint names to move
    float64[] target_joint_rad                      # List of joint angles to move
    bool success                                    # Enable grasp
    string message                                  # Result message
    ```

4.  `get_hand_to_tf` (service) : Checks how to move the hand to the given tf name.
    ```yaml
    # GetHandToTargetTF.srv
    # Request
    string target_frame                             # Frame name to be grasped
    geometry_msgs/TransformStamped tf_differential  # Differential coordinates of Target frame
    ---
    # Result
    geometry_msgs/Pose move_pose                    # Moving pose for grasping
    string[] target_joint_names                     # List of joint names to move
    float64[] target_joint_rad                      # List of joint angles to move
    bool success                                    # Enable grasp
    string message                                  # Result message
    ```

<p align="right">(<a href="#readme-top">back to top</a>)</p>


#### Joints name

The joint names of SOBIT LIGHT and their constants are listed below.

| Joint Number | Joint Name | Joint Constant Name |
| :---: | --- | --- |
| 0 | arm_shoulder_roll_joint  | kArmShoulderRollJoint  |
| 1 | arm_shoulder_pitch_joint | kArmShoulderPitchJoint |
| 2 | arm_elbow_pitch_joint    | kArmElbowPitchJoint    |
| 3 | arm_forearm_roll_joint   | kArmForearmRollJoint   |
| 4 | arm_wrist_pitch_joint    | kArmWristPitchJoint    |
| 5 | arm_wrist_roll_joint     | kArmWristRollJoint     |
| 6 | hand_joint               | kHandJoint             |
| 7 | head_yaw_joint           | kHeadYawJoint          |
| 8 | head_pitch_joint         | kHeadPitchJoint        |

<p align="right">(<a href="#readme-top">back to top</a>)</p>


#### How to set new poses

Poses can be added and edited in the file [pose_list.yaml](sobit_light_library/config/pose_list.yaml). The format is as follows:

```yaml
/**:
  ros__parameters:
    poses:
      - shutdown_pose
      - initial_pose
      - initial_moving_pose
      - detecting_pose
      ...

    initial_pose:
      arm_shoulder_roll  : 0.0
      arm_shoulder_pitch : -1.5708
      arm_elbow_pitch    : 0.0
      arm_forearm_roll   : 0.0
      arm_wrist_pitch    : 0.0
      arm_wrist_roll     : 0.0
      head_yaw           : 0.0
      head_pitch         : 0.0
...
```  

Add the desired pose name to `poses`, and then set the angles for each joint under the pose name.

> [!NOTE]
> You do not need to add the `_joint` suffix to the joint name.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Wheel Controller

This is a summary of information for moving the SOBIT LIGHT moving mechanism.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


#### Moving Methods

1.  `move_wheel_linear` : Perform translational motion (straight-line only, units: m).
    ```yaml
    # MoveWheelLinear.action
    # Goal
    geometry_msgs/Point target_point                # Target Translational Distance
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    geometry_msgs/Point current_point               # Currently displaced distance
    builtin_interfaces/Duration move_time           # Currently elapsed time
    ```  

2.  `move_wheel_rotate` : Perform rotational motion (units: Radian)
    ```yaml
    # MoveWheelRotate.action
    # Goal
    float32 target_yaw                              # Target Rotational Distance
    builtin_interfaces/Duration time_allowance      # Target time length
    ---
    # Result
    bool success                                    # Success / Failure
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # Finished time length
    ---
    # Feedback
    float32 current_yaw                             # Currently rotated angle
    builtin_interfaces/Duration move_time           # Currently elapsed time
    ```

> [!TIP]
> You can also use the Kachaka-API library to move the mobile base. Here you have the Japanese-only [documentation](https://github.com/pf-robotics/kachaka-api/blob/main/docs/kachaka_api_client.ipynb).

</details>

<p align="right">(<a href="#readme-top">back to top</a>)</p>


## Hardware

SOBIT LIGHT is available as open hardware at [OnShape](https://cad.onshape.com/documents/1c0eb7c7c35643f91262c58d/w/47103fedd1427abad418bed6/e/7c302d4657958e64c759a35a).

![SOBIT LIGHT in OnShape](sobit_light/docs/img/sobit_light_onshape.png)

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<details>
<summary>For more information on hardware, please click here.</summary>

### How to download 3D parts

1. Access Onshape.

> [!NOTE]
> You do not need to create an `OnShape` account to download files. However, if you wish to copy the entire document, we recommend that you create an account.

2. Select the part in `Instances` by right-clicking on it.
3. A list will be displayed, press the `Export` button.
4. In the window that appears, there is a `Format` item. Select `STEP`.
5. Finally, press the blue `Export` button to start the download.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Electronic Circuit Diagram

![SOBIT LIGHT Circuit](sobit_light/docs/img/sobit_light_circuit.svg)


> [!CAUTION]
> The default Kachaka charger ONLY allows 100V of current during charging.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<!-- ### Robot Assembly

TBD

<p align="right">(<a href="#readme-top">back to top</a>)</p> -->


### Features

| Item | Details |
| --- | --- |
| Maximum linear velocity | 0.8[m/s] |
| Maximum Rotational Speed | 0.229[rad/s] |
| Base Maximum Payload | 20[kg] |
| Manipulator Maximum Payload | 1.0[kg] |
| Size (LxWxH) | 400 x 450 x 1000[mm] |
| Weight | 16.0[kg] |
| Remote Controller | PS4 |
| LiDAR | unk |
| RGB-D | RealSense D435 or D415 (head, depends on the unit; `head_cam_type:=d435\|d415`), RealSense D405 (hand) |
| Speaker | Jabra Speak 710 |
| Microphone | MKE 400 |
| Actuator (Arm) | 4 x XM540-W150 (shoulder pitch: dual XM540-W150 in parallel, ID2 a drive-mode slave of ID3; elbow pitch; forearm roll), 6 x XM430-W350 (shoulder roll, wrist pitch and roll, hand, head yaw and pitch) |
| Power Supply | Makita 6.0Ah 18V |
| PC Connection | USB + Wireless (Kachaka) |

To know more about the mobile base Kachaka, please have a look at their [specifications site](https://kachaka.zendesk.com/hc/ja/article_attachments/6966050917775) in Japanese.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

<a name="bill-of-materials-bom"></a>

### Bill of Materials (BOM)

> [!NOTE]
> Parts, quantities and prices follow the Japanese README: Japanese shops and prices in yen (being updated).

| Part | Model Number | Quantity | Approx. Unit Cost | Where to Buy |
| --- | --- | --- | --- | --- |
| Kachaka | B1A01 | 1 | ¥245,000 | [link](https://store.kachaka.life/products/detail/50) |
| Kachaka Base | ksh0003 | 1 | ¥13,500 | [link](https://store.kachaka.life/products/detail/57) |
| Makita Battery | BL1860B | 1 | ¥28,300 | [link](https://www.makitatools.com/products/details/BL1860B) |
| Makita Adapter | B0D6R6XSPX | 1 | ¥4,000 | [link](https://www.amazon.co.jp/dp/B0D6R6XSPX) |
| Dynamixel Actuators | XM430-W350-R | 6 | ¥49,600 | [link](https://www.robotis.us/dynamixel-xm430-w350-r/) |
| Dynamixel Actuators | XM540-W150-R | 4 | ¥73,600 | [link](https://www.robotis.us/dynamixel-xm540-w150-r/) |
| Dynamixel Frame | FR12-S102K Set | 2 | ¥3,200 | [link](https://www.robotis.us/fr12-s102k-set) |
| Dynamixel Frame | FR12-H101K Set | 1 | ¥6,900 | [link](https://www.robotis.us/fr12-h101k-set/) |
| Dynamixel Frame | FR12-H104K Set | 1 | ¥6,500 | [link](https://www.robotis.us/fr12-h104k-set/) |
| Dynamixel Frame | FR13-H101K Set | 1 | ¥11,400 | [link](https://www.robotis.us/fr13-h101k-set/) |
| Dynamixel U2D2 | 8809052930103 | 1 | ¥5,500 | [link](https://www.robotis.us/u2d2/) |
| Dynamixel Power Hub | 8809052930530 | 1 | ¥5,500 | [link](https://www.robotis.us/u2d2-power-hub-board-set/) |
| (Optional) USB Hub | B0D1XVNTHJ | 1 | ¥3,700 | [link](https://www.amazon.co.jp/dp/B0D1XVNTHJ) |
| (Optional) Speaker | Jabra Speak 710 | 1 | ¥36,000 | [link](https://www.jabra.com/business/speakerphones/jabra-speak-series/jabra-speak-710/) |
| (Optional) Microphone | MKE 400 | 1 | ¥30,300 | [link](https://www.sennheiser.com/en-ae/catalog/products/microphones/mke-400/mke-400-508898) |
| RealSense (head) | D415 or D435 | 1 | ¥42,000 (D415) | [link](https://www.amazon.co.jp/dp/B07JVGRQZT) |
| (Optional) RealSense | D405 | 1 | ¥42,800 | [link](https://www.amazon.co.jp/dp/B09JBBHVTY) |
| (Optional) Stop Button | HW1B-X411R-MAU | 1 | ¥13,600 | [link](https://jp.misumi-ec.com/vona2/detail/222000393180/?HissuCode=HW1B-X411R-MAU) |
| (Optional) M5Stack Basic V2.7 | K001-V27 | 1 | ¥6,200 | [link](https://shop.m5stack.com/products/esp32-basic-core-lot-development-kit-v2-7) |
| (Optional) ESP32 DevKitC-1-N16R8 | B0DWWY5KTZ | 1 | ¥1,500 | [link](https://www.amazon.co.jp/dp/B0DWWY5KTZ) |
| (Optional) Display | B01CZL6QIQ | 2 | ¥2,200 | [link](https://www.amazon.co.jp/dp/B01CZL6QIQ) |
| Thrust Roller Bearing | AXK1104 | 2 | ¥1,800 | [link](https://jp.misumi-ec.com/vona2/detail/221000058345/?HissuCode=AXK1106) |
| Thrust Roller Bearing | AXK1106 | 1 | ¥1,400 | [link](https://jp.misumi-ec.com/vona2/detail/221000058345/?HissuCode=AXK1106) |
| Aluminium Frame | HFS5-2020-600 | 1 | ¥1,500 | [link](https://jp.misumi-ec.com/vona2/detail/110302683830/?HissuCode=HFS5-2020-600) |
| Aluminium Frame | HFS5-2020-100 | 6 | ¥750 | [link](https://jp.misumi-ec.com/vona2/detail/110302683830/?HissuCode=HFS5-2020-100) |
| Aluminium Frame | HFS5-2020-110 | 1 | ¥750 | [link](https://jp.misumi-ec.com/vona2/detail/110302683830/?HissuCode=HFS5-2020-110) |
| Brackets | HBLFSNK6 | 3 | ¥270 | [link](https://jp.misumi-ec.com/vona2/detail/110300442520/?HissuCode=HBLFSNK6) |
| Socket Head Cap Screws | CSH-ST-M2-4 | 16 | ¥190 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2-4) |
| Socket Head Cap Screws | CSH-ST-M2.5-5 | 54 | ¥60 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-5) |
| Socket Head Cap Screws | CSH-ST-M2.5-6 | 16 | ¥180 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-6) |
| Socket Head Cap Screws | CSH-ST-M2.5-8 | 34 | ¥110 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-8) |
| Socket Head Cap Screws | CSH-ST-M2.5-10 | 10 | ¥180 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-10) |
| Socket Head Cap Screws | CSH-ST-M2.5-12 | 16 | ¥180 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M2.5-12) |
| Socket Head Cap Screws | CSH-ST-M3-5 | 4 | ¥400 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M3-5) |
| Socket Head Cap Screws | CSH-ST-M4-15 | 16 | ¥180 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M4-15) |
| Socket Head Cap Screws | CSH-ST-M5-8 | 50 | ¥40 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-8) |
| Socket Head Cap Screws | CSH-ST-M5-12 | 12 | ¥40 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-12) |
| Socket Head Cap Screws | CSH-ST-M5-15 | 8 | ¥350 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-15) |
| Socket Head Cap Screws | CSH-ST-M5-20 | 4 | ¥580 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-20) |
| Socket Head Cap Screws | CSH-ST-M5-32 | 2 | ¥590 | [link](https://jp.misumi-ec.com/vona2/detail/221000551286/?HissuCode=CSH-ST-M5-32) |
| Nut | LBNR2.5 | 24 | ¥25 | [link](https://jp.misumi-ec.com/vona2/detail/110300250540/?HissuCode=LBNR2.5) |
| Nut | LBNR4 | 16 | ¥80 | [link](https://jp.misumi-ec.com/vona2/detail/110300250540/?HissuCode=LBNR4) |
| Nut | LBNR5 | 26 | ¥80 | [link](https://jp.misumi-ec.com/vona2/detail/110300250540/?HissuCode=LBNR5) |
| Nuts for 5 Series | HNTT5-5 | 44 | ¥100 | [link](https://jp.misumi-ec.com/vona2/detail/110302246150/?HissuCode=HNTT5-5) |
| Power Adapter Plug Jack | B0BV8XCTC9 | 2 | ¥950 | [link](https://www.amazon.co.jp/dp/B0BV8XCTC9) |
| eSUN Black Filament | ePLA+HS175B1KG-2SPOOL-US | 1 | ¥5,200 | [link](https://www.amazon.co.jp/dp/B0D7Q1JYZM) |
| (Optional) eSUN Blue Filament | ePLA+HS175U1KG-US | 1 | ¥2,800 | [link](https://www.amazon.co.jp/dp/B0CQT8VKF7) |

Total Approx. Cost (w/ Optional Items): **¥1,175,000**

Total Approx. Cost (w/o Optional Items): **¥1,030,000**

> [!IMPORTANT]
> Prices may vary depending on the retailer. Please check each link for the latest prices.

</details>

<p align="right">(<a href="#readme-top">back to top</a>)</p>

<!-- MILESTONE -->
## Milestone

- [x] OSS
    - [x] Improved documentation
    - [x] Unified coding style
- [x] Add support to action communication

See the [open issues][issues-url] for a full list of proposed features (and known issues).

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<!-- ACKNOWLEDGMENTS -->
## References

* [Kachaka API](https://github.com/pf-robotics/kachaka-api)
* [Dynamixel Hardware](https://github.com/dynamixel-community/dynamixel_hardware)
* [ROS Jazzy](https://docs.ros.org/en/jazzy/index.html)
* [ros2_control](https://control.ros.org/)
* [gz_ros2_control](https://github.com/ros-controls/gz_ros2_control)

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- MARKDOWN LINKS & IMAGES -->
<!-- https://www.markdownguide.org/basic-syntax/#reference-style-links -->
[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/sobit_light.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/sobit_light/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/sobit_light.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/sobit_light/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/sobit_light.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/sobit_light/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/sobit_light.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/sobit_light/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/sobit_light.svg?style=for-the-badge
[license-url]: LICENSE
