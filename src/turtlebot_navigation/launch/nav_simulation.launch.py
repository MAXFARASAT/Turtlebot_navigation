from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # === Package paths ===
    tb3_gazebo_pkg = get_package_share_directory('turtlebot3_gazebo')
    tb3_desc_pkg = get_package_share_directory('turtlebot3_description')
    tb3_nav2_pkg = get_package_share_directory('nav2_bringup')
    tb3_nav_pkg = get_package_share_directory('turtlebot_navigation')

    # === Files ===
    world_file = os.path.join(tb3_gazebo_pkg, 'worlds', 'turtlebot3_world.world')
    urdf_file = os.path.join(tb3_desc_pkg, 'urdf', 'turtlebot3_burger.urdf')
    params_file = os.path.join(tb3_nav_pkg, 'config', 'nav2_params.yaml')
    map_file = os.path.join(tb3_nav_pkg, 'maps', 'map.yaml')
    rviz_config = os.path.join(tb3_nav_pkg, 'rviz', 'nav2_default_view.rviz')

    # === Launch Arguments ===
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # === Gazebo ===
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_pkg, 'launch', 'turtlebot3_world.launch.py')
        )
    )

    # === Navigation2 bringup ===
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_nav2_pkg, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'map': map_file,
        }.items(),
    )

    # === Nav Commander Node ===
    nav_commander = Node(
        package='turtlebot_navigation',
        executable='nav_commander',
        name='nav_commander',
        output='screen',
        parameters=[{'use_sim_time': True}],
        remappings=[('/scan', '/scan')],
    )

    # === RViz2 ===
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    # === Launch Description ===
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gazebo,
        nav2_launch,
        nav_commander,
        rviz2,
    ])
