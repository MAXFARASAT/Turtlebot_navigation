#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/point.hpp"
#include <algorithm>
#include <limits>

class ObstacleDetector : public rclcpp::Node
{
public:
    ObstacleDetector() : Node("obstacle_detector")
    {
        // Declare and get parameters
        this->declare_parameter<double>("safety_distance", 0.5);
        safety_distance_ = this->get_parameter("safety_distance").as_double();

        // Subscribers and publishers
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&ObstacleDetector::scanCallback, this, std::placeholders::_1));

        obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("obstacle_detected", 10);
        closest_point_pub_ = this->create_publisher<geometry_msgs::msg::Point>("closest_obstacle_point", 10);

        RCLCPP_INFO(this->get_logger(), "✅ ObstacleDetector node started (safety_distance = %.2f m)", safety_distance_);
    }

private:
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double min_range = std::numeric_limits<double>::infinity();
        int min_index = -1;

        // Find closest valid range
        for (size_t i = 0; i < msg->ranges.size(); ++i)
        {
            double r = msg->ranges[i];
            if (std::isfinite(r) && r < min_range)
            {
                min_range = r;
                min_index = static_cast<int>(i);
            }
        }

        std_msgs::msg::Bool obstacle_msg;
        obstacle_msg.data = (min_range < safety_distance_);
        obstacle_pub_->publish(obstacle_msg);

        // Publish the position of closest obstacle (in robot frame)
        geometry_msgs::msg::Point point;
        if (min_index >= 0)
        {
            double angle = msg->angle_min + min_index * msg->angle_increment;
            point.x = min_range * std::cos(angle);
            point.y = min_range * std::sin(angle);
            point.z = 0.0;
            closest_point_pub_->publish(point);
        }

        // Log detection info
        if (obstacle_msg.data)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "🚨 Obstacle detected within %.2f m (closest = %.2f m)", safety_distance_, min_range);
        }
        else
        {
            RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                  "No obstacles nearby (closest = %.2f m)", min_range);
        }
    }

    // ROS members
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr closest_point_pub_;

    double safety_distance_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleDetector>());
    rclcpp::shutdown();
    return 0;
}
