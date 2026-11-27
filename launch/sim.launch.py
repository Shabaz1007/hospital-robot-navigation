"""Start Gazebo Harmonic with the hospital world and spawn the hospital robot.

    ros2 launch hospital_robot_gazebo sim.launch.py
    ros2 launch hospital_robot_gazebo sim.launch.py headless:=true      # no Gazebo GUI
    ros2 launch hospital_robot_gazebo sim.launch.py moving_visitors:=false
    ros2 launch hospital_robot_gazebo sim.launch.py render_engine_gui:=ogre    # VMs
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('hospital_robot_gazebo')
    desc_pkg = get_package_share_directory('hospital_robot_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    x, y, yaw = LaunchConfiguration('x'), LaunchConfiguration('y'), LaunchConfiguration('yaw')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg, 'urdf', 'hospital_robot_sim.urdf.xacro')]),
        value_type=str)

    # Gazebo resolves package://hospital_robot_description/meshes/... through this path
    resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_pkg))

    # ogre2 = Gazebo default; ogre = lighter engine that works better in VMs
    # sensors (server) and window (gui) can use different engines:
    # ogre2 = Gazebo default; ogre = lighter engine for the window in VMs
    gz_args = PythonExpression([
        "'-r -v 2 ", world,
        " --render-engine-server ", LaunchConfiguration('render_engine_server'),
        " --render-engine-gui ", LaunchConfiguration('render_engine_gui'),
        "' + (' -s' if '", headless, "' == 'true' else '')"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'hospital_robot',
                   '-x', x, '-y', y, '-z', '0.02', '-Y', yaw])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_bridge.yaml'),
                     'use_sim_time': True}])

    visitors = [
        Node(package='hospital_robot_gazebo', executable='moving_visitor.py',
             name=f'{name}_walker', output='screen',
             condition=IfCondition(LaunchConfiguration('moving_visitors')),
             parameters=[{'model_name': name, 'axis': axis, 'distance': dist,
                          'speed': speed, 'start_x': sx, 'start_y': sy,
                          'robot_spawn_x': ParameterValue(x, value_type=float),
                          'robot_spawn_y': ParameterValue(y, value_type=float),
                          'yield_radius': 3.0, 'use_sim_time': True}])
        # name, axis, travel (m), speed (m/s), start x, y -- keep in sync with tools/hospital_layout.py
        for name, axis, dist, speed, sx, sy in [('visitor_1', 'along_y', 2.0, 0.35, -1.0, -1.0),
                                                ('visitor_2', 'x', 8.0, 0.45, 2.0, 0.9)]
    ]

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'hospital.sdf')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('render_engine_server', default_value='ogre2'),
        DeclareLaunchArgument('render_engine_gui', default_value='ogre2'),
        DeclareLaunchArgument('moving_visitors', default_value='true'),
        DeclareLaunchArgument('x', default_value='-12.5'),
        DeclareLaunchArgument('y', default_value='-6.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        resource_path,
        gazebo,
        robot_state_publisher,
        bridge,
        TimerAction(period=3.0, actions=[spawn]),
        TimerAction(period=8.0, actions=visitors),
    ])
