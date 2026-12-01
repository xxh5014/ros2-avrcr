#ifndef ODOM_PUBLISHER_HPP
#define ODOM_PUBLISHER_HPP

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <memory>

namespace avrcr_cpp_pkg {

class OdomPublisher : public rclcpp::Node
{
    public:
        explicit OdomPublisher(const rclcpp::NodeOptions & options);

    private:
        void timer_callback();
        void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);

        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_;
        
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
        rclcpp::TimerBase::SharedPtr timer_;

        // 机器人位姿
        double x_;
        double y_;
        double yaw_;

        // 当前速度（由 cmd_vel 控制）
        double linear_vel_;
        double angular_vel_;

        // 车轮参数
        double wheel_radius_;       // 车轮半径 (m)
        double wheel_separation_;   // 两轮间距 (m)
        double left_wheel_pos_;     // 左轮累计转角 (rad)
        double right_wheel_pos_;    // 右轮累计转角 (rad)


        bool publish_tf_;  // 是否发布 TF
        rclcpp::Time last_time_;
    };

}
#endif