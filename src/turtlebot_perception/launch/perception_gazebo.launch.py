from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package paths
    turtlebot3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    turtlebot3_description = get_package_share_directory('turtlebot3_description')

    # Default world file
    world = LaunchConfiguration('world')
    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(turtlebot3_gazebo, 'worlds', 'turtlebot3_world.world'),
        description='World file to load'
    )

    # Launch Gazebo with TurtleBot3 Burger (this includes the LIDAR /scan plugin)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot3_gazebo, 'launch', 'turtlebot3_world.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    # Run your obstacle detector node
    obstacle_detector_node = Node(
        package='turtlebot_perception',
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen',
        parameters=[{'safety_distance': 0.5}]
    )

    # Launch RViz2 (optional: using TurtleBot3 model.rviz)
    rviz_config_file = os.path.join(turtlebot3_description, 'rviz', 'model.rviz')
    rviz_launch = ExecuteProcess(
        cmd=['rviz2', '-d', rviz_config_file],
        output='screen'
    )

    return LaunchDescription([
        declare_world_cmd,
        gazebo_launch,
        obstacle_detector_node,
        rviz_launch
    ])
