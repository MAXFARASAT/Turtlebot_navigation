# nav_gazebo.launch.py
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    # Configure turtlebot3 model env variable externally or here
    tb3_gazebo_share = FindPackageShare(package='turtlebot3_gazebo').find('turtlebot3_gazebo')
    nav2_bringup_share = FindPackageShare(package='nav2_bringup').find('nav2_bringup')
    pkg_share = FindPackageShare(package='turtlebot_navigation').find('turtlebot_navigation')

    # Include turtlebot3 world (it spawns robot and starts gazebo)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_gazebo_share, 'launch', 'turtlebot3_world.launch.py'))
    )

    # Include Nav2 bringup (assumes nav2 installed and default params usable for turtlebot3)
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')),
        # If you have a nav2_params.yaml you can pass it via launch_arguments={'params_file': '/path/to/params.yaml'}.items()
    )

    # navigation commander node
    nav_node = Node(
        package='turtlebot_navigation',
        executable='nav_commander',
        name='nav_commander',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            # example: target goal parameters (customize)
            'goal_x': 2.0,
            'goal_y': 0.0,
            'goal_yaw': 0.0,
            'obstacle_cancel_distance': 0.5,
            'recovery_offset': 0.3
        }]
    )

    # RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'launch', 'nav_view.rviz')],
        output='screen'
    )

    return LaunchDescription([
        gazebo_launch,
        nav2_launch,
        nav_node,
        rviz
    ])
