#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "turtlesim/msg/pose.hpp"
#include <cmath>

class PIDControllerNode : public rclcpp::Node {
public:
    PIDControllerNode() : Node("pid_controller_node") {
        // Publisher to control the robot's velocity
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);

        // Subscriber to receive the robot's live position & orientation
        pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose", 10,
            std::bind(&PIDControllerNode::pose_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Closed-Loop PID Controller Initialized. Driving to Goal!");
    }

private:
    void pose_callback(const turtlesim::msg::Pose::SharedPtr current_pose) {
        auto cmd_msg = geometry_msgs::msg::Twist();

        // Target coordinates in the 2D plane
        double target_x = 8.0;
        double target_y = 8.0;

        // 1. Calculate Spatial Errors
        double dx = target_x - current_pose->x;
        double dy = target_y - current_pose->y;
        double distance_error = std::sqrt(dx * dx + dy * dy);

        // 2. Calculate Heading Angle Error
        double desired_theta = std::atan2(dy, dx);
        double angle_error = desired_theta - current_pose->theta;

        // Normalize angle error between -PI and PI to prevent spinning loops
        while (angle_error > M_PI) angle_error -= 2.0 * M_PI;
        while (angle_error < -M_PI) angle_error += 2.0 * M_PI;

        // 3. Proportional Gains (Kp)
        double kp_linear = 1.0;
        double kp_angular = 4.0;

        // 4. Closed-Loop Control Logic
        if (distance_error > 0.1) {
            cmd_msg.linear.x = kp_linear * distance_error;
            cmd_msg.angular.z = kp_angular * angle_error;
        } else {
            // Target reached: Stop robot
            cmd_msg.linear.x = 0.0;
            cmd_msg.angular.z = 0.0;
            RCLCPP_INFO_ONCE(this->get_logger(), "Target Reached Successfully!");
        }

        cmd_pub_->publish(cmd_msg);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PIDControllerNode>());
    rclcpp::shutdown();
    return 0;
}
