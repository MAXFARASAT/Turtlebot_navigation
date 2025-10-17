**TurtleBotTask**: Autonomous Navigation & Perception using ROS 2 Humble

This project implements a combined autonomous navigation and perception system and their interaction
by integratig Nav2 (Navigation 2) stack, Gazebo, and RViz for real-time simulation, mapping, and obstacle avoidance.

**Supported OS**
Ubuntu 22.04 LTS

**ROS 2 Distribution**
ROS 2 Humble Hawksbill

**Installation**

Install ROS 2 navigation and perception dependencies:

sudo apt update && sudo apt install -y \
  ros-humble-desktop-full \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros \
  ros-humble-nav2-bringup \
  ros-humble-turtlebot3* \
  ros-humble-cartographer \
  ros-humble-tf2-tools \
  python3-colcon-common-extensions \
  python3-argcomplete \
  ros-humble-rviz2 \
  ros-humble-diagnostic-updater


Codebase Setup
# Create and initialize the workspace
mkdir -p ~/TurtleBotTask/src
cd ~/TurtleBotTask


Source ROS 2 environment before deployment or running any ROS2 commands
source /opt/ros/humble/setup.bash

Build all the packages
colcon build --symlink-install 
source install/setup.bash

**Perception Stack Launch**
This launches the perception node (e.g., obstacle detection or laser-based mapping) and RViz for visualization.
ros2 launch turtlebot_perception perception_gazebo.launch.py

This file will do that following ->
Starts Gazebo with the TurtleBot model
Launches a LaserScan publisher (/scan)
Opens RViz configured to visualize robot sensors and map topics

**Please Note:** If you do not see /scan data, ensure the laser plugin is correctly loaded in the robot’s URDF or SDF.

**Navigation Stack Launch**
Launch the Nav2 stack along with AMCL, Map Server, and BT Navigator:
ros2 launch turtlebot_navigation navigation_gazebo.launch.py

This launch file does the following
Starts Gazebo world with the robot
Loads the Nav2 stack components:
map_server
amcl
planner_server
controller_server
bt_navigator
Opens RViz for navigation visualization

**Configuration Files**
src/turtlebot_navigation/config/
Example: nav2_bt_navigator.yaml
bt_navigator:
  ros__parameters:
    use_sim_time: true
    default_bt_xml_filename: "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml"

Example: controller_server.yaml
controller_server:
  ros__parameters:
    use_sim_time: true
    controller_frequency: 20.0
    controller_plugins: ["FollowPath"]

    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      max_vel_x: 0.22
      min_vel_x: 0.1
      max_vel_theta: 2.84
      min_vel_theta: 1.0
      acc_lim_x: 2.5
      acc_lim_theta: 3.2
      lateral_goal_tolerance: 0.1
      yaw_goal_tolerance: 0.05
      xy_goal_tolerance: 0.10
      prune_plan: true

**Lifecycle Activation**

After launching navigation, you may need to activate lifecycle nodes manually.
Check current states:

ros2 lifecycle get /bt_navigator
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /amcl

Activate if necessary:

ros2 lifecycle set /map_server activate
ros2 lifecycle set /amcl activate
ros2 lifecycle set /controller_server activate
ros2 lifecycle set /planner_server activate
ros2 lifecycle set /bt_navigator activate

**Setting Initial Pose**
Before navigation starts, AMCL needs an initial pose:

ros2 topic pub /initialpose geometry_msgs/PoseWithCovarianceStamped "
header:
  frame_id: 'map'
pose:
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {w: 1.0}
  covariance: [0.25, 0, 0, 0, 0, 0,
               0, 0.25, 0, 0, 0, 0,
               0, 0, 0.25, 0, 0, 0,
               0, 0, 0, 0.25, 0, 0,
               0, 0, 0, 0, 0.25, 0,
               0, 0, 0, 0, 0, 0.0685389]" -1

**Sending a Navigation Goal**

Once all nodes are active and AMCL has localized the robot, send a goal:

ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {frame_id: 'map'},
    pose: {
      position: {x: 2.0, y: 1.0, z: 0.0},
      orientation: {z: 0.0, w: 1.0}
    }
  }
}"

Monitor result:
SUCCEEDED → robot reached target
ABORTED → recheck map or transforms (tf2_tools view_frames)

**Debugging Tips For Common Issues**

No transform from map to base_link
ros2 run tf2_tools view_frames
Ensure /map, /odom, and /base_link form a connected tree.

Goal rejected
Verify bt_navigator is active and map_server + amcl are publishing transforms.

Robot not visible in RViz
Confirm your robot model (turtlebot3_waffle, etc.) is spawned and /tf data is updating.

**Clean and Rebuild**

If builds or parameters become inconsistent:

rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash

**Troubleshooting Guide**
**NOTE:** When building and deploying the project I faced the below issues on which I have given a quick trouble shooting guide in case the reviewer faces them as well
1. Controller or Planner Fails to Configure
Symptom:
ros2 lifecycle set /controller_server configure
→ fails with "Transition failed" or "timeout"
Cause:
Missing parameters in controller_server.yaml
Map server or AMCL not yet active (Nav2 needs valid transforms)
Fix:
ros2 lifecycle set /map_server configure
ros2 lifecycle set /amcl configure
ros2 lifecycle set /controller_server configure
ros2 lifecycle set /planner_server configure
ros2 lifecycle set /bt_navigator configure
ros2 lifecycle set /controller_server activate

Then confirm states:
ros2 lifecycle list
Ensure all nodes show active [1].

2. “No Transform from map to base_link”
Symptom:
RViz or navigation output:

Lookup would require extrapolation into the future
Transform map -> base_link not found
Cause:
amcl or robot_state_publisher not publishing transforms
TF tree incomplete or mismatched frame IDs
Fix:
Check TF connectivity:
ros2 run tf2_tools view_frames
Then open frames.pdf and verify:
map → odom → base_link

Ensure use_sim_time is true in all YAML files
Confirm /odom topic is being published from Gazebo
Make sure robot_state_publisher node is running with correct URDF.

**Summary Workflow**
Step	Command	Purpose
1	colcon build --symlink-install	Build workspace
2	ros2 launch turtlebot_perception perception_gazebo.launch.py	Start perception
3	ros2 launch turtlebot_navigation navigation_gazebo.launch.py	Start navigation
4	ros2 lifecycle set /bt_navigator activate	Activate BT navigator
5	ros2 topic pub /initialpose ...	Set initial robot pose
6	ros2 action send_goal /navigate_to_pose ...	Send navigation goal
