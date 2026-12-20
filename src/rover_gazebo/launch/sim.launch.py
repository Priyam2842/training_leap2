"""Spawn the training rover (wheel encoders only) in the MarsYard.

    ros2 launch rover_gazebo sim.launch.py                    # MarsYard, start S1
    ros2 launch rover_gazebo sim.launch.py start:=S4
    ros2 launch rover_gazebo sim.launch.py world:=flat
    ros2 launch rover_gazebo sim.launch.py start:=custom x:=2 y:=5 yaw:=0.0
    ros2 launch rover_gazebo sim.launch.py headless:=true rviz:=false
    ros2 launch rover_gazebo sim.launch.py headless:=true headless_rendering:=true   # no display
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

# Official ERC 2026 MarsYard start locations (x, y, z) in the survey frame.
STARTS = {
    'S1': (0.000, 0.000, 0.000),
    'S2': (0.000, 26.427, 0.138),
    'S3': (10.709, 6.918, 0.067),
    'S4': (11.210, 17.881, 0.100),
    'S5': (13.223, 25.658, -0.035),
    'S6': (-9.428, 15.824, -0.302),
    'S7': (-8.970, 22.831, -0.180),
    'S8': (-15.676, 4.991, -0.280),
    'S9': (7.160, -4.762, -0.095),
}
YARD_CENTRE = (0.0, 14.0)
DROP_HEIGHT = 0.15  # spawn this far above the ground, let it settle


def _spawn_pose(context):
    world = LaunchConfiguration('world').perform(context)
    start = LaunchConfiguration('start').perform(context)
    yaw_arg = LaunchConfiguration('yaw').perform(context)

    if world == 'flat' or start == 'custom':
        x = float(LaunchConfiguration('x').perform(context))
        y = float(LaunchConfiguration('y').perform(context))
        z = float(LaunchConfiguration('z').perform(context))
        yaw = float(yaw_arg) if yaw_arg else 0.0
    else:
        if start not in STARTS:
            raise RuntimeError(f"start:={start} is not one of {sorted(STARTS)} or 'custom'")
        x, y, z = STARTS[start]
        # Default heading: face the centre of the yard.
        yaw = (float(yaw_arg) if yaw_arg else
               math.atan2(YARD_CENTRE[1] - y, YARD_CENTRE[0] - x))
    return x, y, z + DROP_HEIGHT, yaw


def _launch_setup(context):
    gz_share = get_package_share_directory('rover_gazebo')
    desc_share = get_package_share_directory('rover_description')
    use_sim_time = {'use_sim_time': True}

    world = LaunchConfiguration('world').perform(context)
    world_file = os.path.join(gz_share, 'worlds',
                              'marsyard2026.sdf' if world == 'marsyard' else f'{world}.sdf')
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    egl = LaunchConfiguration('headless_rendering').perform(context) == 'true'
    x, y, z, yaw = _spawn_pose(context)

    actions = []

    actions.append(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ':'.join(filter(None, [
        os.path.dirname(desc_share),          # resolves package://rover_description
        os.path.join(gz_share, 'models'),
        os.path.join(gz_share, 'worlds'),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]))))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        # headless: server only (render sensors still use the desktop's GL).
        # headless_rendering: EGL, for machines with no display at all
        # (servers, containers). Not every GPU driver supports it.
        launch_arguments={'gz_args': f"{world_file} -r"
                                     f"{' -s' if headless else ''}"
                                     f"{' --headless-rendering' if egl else ''}",
                          'on_exit_shutdown': 'true'}.items(),
    ))

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc_share, 'urdf', 'rover.urdf.xacro')]),
        value_type=str)

    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}, use_sim_time]))

    actions.append(Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'rover', '-topic', 'robot_description',
                   '-x', f'{x:.4f}', '-y', f'{y:.4f}', '-z', f'{z:.4f}',
                   '-Y', f'{yaw:.4f}']))

    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='core_bridge',
        output='screen',
        parameters=[{'config_file': os.path.join(gz_share, 'config', 'bridge.yaml')},
                    use_sim_time]))

    # Optional second bridge for sensors added in rover_description/urdf/sensors.xacro.
    sensor_bridge = LaunchConfiguration('sensor_bridge').perform(context)
    if sensor_bridge and os.path.isfile(sensor_bridge):
        with open(sensor_bridge) as f:
            entries = yaml.safe_load(f) or []
        if entries:
            actions.append(Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                name='sensor_bridge', output='screen',
                parameters=[{'config_file': sensor_bridge}, use_sim_time]))

    actions.append(Node(
        package='rover_gazebo', executable='wheel_encoder_sim.py', output='screen',
        parameters=[os.path.join(gz_share, 'config', 'wheel_encoders.yaml'), use_sim_time]))

    actions.append(Node(
        package='rover_gazebo', executable='rocker_differential.py', output='screen',
        parameters=[use_sim_time]))

    actions.append(Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', os.path.join(desc_share, 'rviz', 'rover_camara.rviz')],
        parameters=[use_sim_time],
        condition=IfCondition(LaunchConfiguration('rviz'))))


    # add ekf node and wheelOdomPub

    actions.append(Node(
            package='rover_gazebo',
            executable='wheel_odom_pub.py',
            name='wheel_odom_pub',
            output='screen',
            parameters=[use_sim_time]
        ))

    actions.append(Node(
                package='rover_gazebo',
                executable='lidar_odom_icp.py',
                name='lidar_odom_icp_node',
                output='screen',
                parameters=[use_sim_time]
            ))

    EKF_yaml_path = os.path.join(gz_share, 'config', 'ekf.yaml')
    actions.append(Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[EKF_yaml_path, use_sim_time]
            ))

    return actions


def generate_launch_description():
    gz_share = get_package_share_directory('rover_gazebo')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='marsyard',
                              choices=['marsyard', 'flat'],
                              description='marsyard (ERC 2026 MarsYard) or flat (debug plane)'),
        DeclareLaunchArgument('start', default_value='S1',
                              description='MarsYard start S1..S9, or "custom" to use x/y/z/yaw'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0',
                              description='Ground height at x,y (spawn adds a small drop)'),
        DeclareLaunchArgument('yaw', default_value='',
                              description='Heading [rad]. Empty = face the yard centre'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run the Gazebo server without GUI'),
        DeclareLaunchArgument('headless_rendering', default_value='false',
                              description='Render camera/LiDAR sensors via EGL (no display needed)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('sensor_bridge',
                              default_value=os.path.join(gz_share, 'config', 'sensor_bridge.yaml'),
                              description='Bridge YAML for sensors added in sensors.xacro'),
        OpaqueFunction(function=_launch_setup),
    ])
