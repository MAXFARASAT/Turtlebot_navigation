from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    gazebo_ros = get_package_share_directory('gazebo_ros')
    turtlebot_description = get_package_share_directory('turtlebot3_description')

    world = os.path.join(turtlebot_description, 'worlds', 'empty.world')
    rviz_config = os.path.join(turtlebot_description, 'rviz', 'turtlebot_view.rviz')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config]
    )

    return LaunchDescription([gazebo, rviz])