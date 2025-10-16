#include <memory>
#include <string>
#include <chrono>
#include <cmath>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

using namespace std::chrono_literals;

class NavCommander : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigate = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  NavCommander()
  : Node("nav_commander")
  {
    this->declare_parameter<double>("goal_x", 2.0);
    this->declare_parameter<double>("goal_y", 0.0);
    this->declare_parameter<double>("goal_yaw", 0.0);
    this->declare_parameter<double>("obstacle_cancel_distance", 0.5); // m
    this->declare_parameter<double>("recovery_offset", 0.3); // lateral offset to try

    goal_x_ = this->get_parameter("goal_x").as_double();
    goal_y_ = this->get_parameter("goal_y").as_double();
    goal_yaw_ = this->get_parameter("goal_yaw").as_double();
    obstacle_cancel_distance_ = this->get_parameter("obstacle_cancel_distance").as_double();
    recovery_offset_ = this->get_parameter("recovery_offset").as_double();

    closest_pt_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      "closest_obstacle_point", 10,
      std::bind(&NavCommander::closestPointCallback, this, std::placeholders::_1));
    
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", 10,
    std::bind(&NavCommander::scanCallback, this, std::placeholders::_1));

    // create action client for nav2
    nav_to_pose_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    RCLCPP_INFO(this->get_logger(), "Waiting for navigate_to_pose action server...");
    if (!nav_to_pose_client_->wait_for_action_server(10s)) {
      RCLCPP_ERROR(this->get_logger(), "navigate_to_pose action server not available after 10s");
      // still continue; we'll retry when sending goal
    } else {
      RCLCPP_INFO(this->get_logger(), "navigate_to_pose action server available.");
    }

    // Launch initial goal after a small delay to let nav2 come up
    timer_ = this->create_wall_timer(1500ms, std::bind(&NavCommander::sendInitialGoal, this));
  }

private:
  void sendInitialGoal()
  {
    timer_->cancel(); // fire once
    send_goal(goal_x_, goal_y_, goal_yaw_);
  }

  geometry_msgs::msg::PoseStamped makePose(double x, double y, double yaw)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = this->now();
    pose.header.frame_id = "map";  // Nav2 expects map frame for global goals
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;

    // yaw to quaternion
    double cy = std::cos(yaw * 0.5);
    double sy = std::sin(yaw * 0.5);
    double cp = 1.0; // pitch = 0
    double sp = 0.0;
    double cr = cy;
    double sr = sy;
    pose.pose.orientation.w = cr * cp * cy + sr * sp * sy;
    pose.pose.orientation.x = sr * cp * cy - cr * sp * sy;
    pose.pose.orientation.y = cr * sp * cy + sr * cp * sy;
    pose.pose.orientation.z = cr * cp * sy - sr * sp * cy;

    return pose;
  }

  void send_goal(double x, double y, double yaw)
  {
    if (!nav_to_pose_client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(this->get_logger(), "Action server not available, cannot send goal.");
      return;
    }

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose = makePose(x, y, yaw);

    RCLCPP_INFO(this->get_logger(), "Sending goal: x=%.2f y=%.2f yaw=%.2f", x, y, yaw);

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback = [this](std::shared_ptr<GoalHandleNavigate> gh) {
      if (!gh) {
        RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      } else {
        RCLCPP_INFO(this->get_logger(), "Goal accepted, waiting for result");
        current_goal_handle_ = gh;
      }
    };

    send_goal_options.feedback_callback =
      [this](std::shared_ptr<GoalHandleNavigate>, const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
        // feedback contains current pose and distance_remaining
        if (feedback && feedback->distance_remaining >= 0.0) {
          // optionally log
          // RCLCPP_DEBUG(this->get_logger(), "distance remaining: %.2f", feedback->distance_remaining);
        }
      };

    send_goal_options.result_callback =
      [this](const GoalHandleNavigate::WrappedResult & result) {
        using namespace rclcpp_action;
        if (result.code == ResultCode::SUCCEEDED) {
          RCLCPP_INFO(this->get_logger(), "Goal succeeded!");
        } else if (result.code == ResultCode::CANCELED) {
          RCLCPP_WARN(this->get_logger(), "Goal was canceled");
        } else {
          RCLCPP_ERROR(this->get_logger(), "Goal failed with code: %d", static_cast<int>(result.code));
        }
        current_goal_handle_.reset();
      };

    nav_to_pose_client_->async_send_goal(goal_msg, send_goal_options);
  }

  void obstacleDetected(float distance, float angle)
  {
    if (current_goal_handle_)
    {
      RCLCPP_INFO(this->get_logger(), "Canceling current goal due to obstacle (%.2f m ahead)", distance);
      nav_to_pose_client_->async_cancel_goal(current_goal_handle_);
    }

    // Compute a simple replan offset (side step)
    double try_x = goal_x_;
    double try_y = goal_y_ + ((angle > 0) ? recovery_offset_ : -recovery_offset_);

    RCLCPP_INFO(this->get_logger(), "Attempting replan offset y=%.2f", try_y);
    send_goal(try_x, try_y, goal_yaw_);
  }

  void closestPointCallback(const geometry_msgs::msg::Point::SharedPtr pt)
  {
    std::lock_guard<std::mutex> lock(closest_mtx_);
    closest_point_ = *pt;
  }

  void attempt_recovery_and_replan()
  {
    geometry_msgs::msg::Point pt;
    {
      std::lock_guard<std::mutex> lock(closest_mtx_);
      pt = closest_point_;
    }

    // If obstacle is unknown, try small rotation-in-place by sending a nearby temporary goal
    double obs_dist = std::hypot(pt.x, pt.y);
    RCLCPP_INFO(this->get_logger(), "Closest obstacle distance ~ %.2f m", obs_dist);

    // Simple strategy:
    // - If obstacle is close (< obstacle_cancel_distance_), attempt lateral offset and resend original goal.
    // - Else, just resend the original goal.
    if (obs_dist > 0.0 && obs_dist < obstacle_cancel_distance_) {
      // compute a small lateral offset goal (try both left and right)
      double try_x = goal_x_;
      double try_y = goal_y_ + recovery_offset_;
      RCLCPP_INFO(this->get_logger(), "Attempting lateral replan to offset y=%.2f", try_y);
      send_goal(try_x, try_y, goal_yaw_);
      // after short delay, schedule original goal again
      std::this_thread::sleep_for(1500ms);
      RCLCPP_INFO(this->get_logger(), "Resending original goal");
      send_goal(goal_x_, goal_y_, goal_yaw_);
    } else {
      RCLCPP_INFO(this->get_logger(), "Resending original goal");
      send_goal(goal_x_, goal_y_, goal_yaw_);
    }
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    float min_dist = std::numeric_limits<float>::infinity();
    float min_angle = 0.0;

    // iterate over scan ranges to find nearest obstacle
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
      float r = msg->ranges[i];
      if (std::isfinite(r) && r < min_dist)
      {
        min_dist = r;
        min_angle = msg->angle_min + i * msg->angle_increment;
      }
    }

    if (min_dist < obstacle_cancel_distance_)
    {
      RCLCPP_WARN(this->get_logger(), "Obstacle detected at %.2f m, angle %.2f rad", min_dist, min_angle);
      obstacleDetected(min_dist, min_angle);
    }
  }

  // Subscriptions
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr closest_pt_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;


  // action client
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_to_pose_client_;
  std::shared_ptr<GoalHandleNavigate> current_goal_handle_;

  // parameters
  double goal_x_, goal_y_, goal_yaw_;
  double obstacle_cancel_distance_;
  double recovery_offset_;

  geometry_msgs::msg::Point closest_point_;
  std::mutex closest_mtx_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<NavCommander>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
