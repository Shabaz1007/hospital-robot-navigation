"""Nav2 for the hospital robot (run AFTER sim.launch.py is up).

    # navigate on the pre-built hospital map (AMCL localisation)
    ros2 launch hospital_robot_gazebo navigation.launch.py

    # build the map yourself with SLAM while navigating / teleoperating
    ros2 launch hospital_robot_gazebo navigation.launch.py slam:=true

This launches the Nav2 servers directly (not nav2_bringup) so that no unused
servers (e.g. docking_server) need configuring.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nav_nodes(context):
    pkg = get_package_share_directory('hospital_robot_gazebo')
    params = LaunchConfiguration('params_file').perform(context)
    slam = LaunchConfiguration('slam').perform(context).lower() == 'true'
    use_cm = LaunchConfiguration('use_collision_monitor').perform(context).lower() == 'true'
    map_yaml = LaunchConfiguration('map').perform(context)
    sim = {'use_sim_time': True}
    actions = []

    # ---------------- localisation: AMCL on a saved map, or SLAM ----------------
    if slam:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'use_sim_time': 'true',
                              'slam_params_file': os.path.join(pkg, 'config', 'slam_params.yaml')}.items()))
    else:
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 output='screen', parameters=[params, sim, {'yaml_filename': map_yaml}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 output='screen', parameters=[params, sim]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        ]

    # ---------------- navigation servers ----------------
    # controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
    #            -> collision_monitor -> cmd_vel -> Gazebo DiffDrive
    smoother_out = 'cmd_vel_smoothed' if use_cm else 'cmd_vel'
    names = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'velocity_smoother', 'bt_navigator', 'waypoint_follower']
    actions += [
        Node(package="nav2_controller", executable="controller_server", name="controller_server", output="screen",
             parameters=[params, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_smoother', executable='smoother_server', name='smoother_server',
             output='screen', parameters=[params, sim]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params, sim]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[params, sim],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', smoother_out)]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params, sim]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen', parameters=[params, sim]),
    ]
    if use_cm:
        names.insert(5, 'collision_monitor')
        actions.append(Node(package='nav2_collision_monitor', executable='collision_monitor',
                            name='collision_monitor', output='screen', parameters=[params, sim]))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_navigation', output='screen',
                        parameters=[sim, {'autostart': True, 'node_names': names}]))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('hospital_robot_gazebo')
    # top-down view of the whole hospital, 1 m grid, Nav2 Goal tool + Navigation 2 panel
    rviz_cfg = os.path.join(pkg, 'config', 'hospital_nav.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'hospital_map.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('use_collision_monitor', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nav_nodes),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}], output='screen',
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
