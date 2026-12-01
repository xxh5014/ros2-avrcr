#include "avrcr_cpp_pkg/odom_publisher.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <cmath>

using namespace std::chrono_literals;

namespace avrcr_cpp_pkg {

    OdomPublisher::OdomPublisher(
        const rclcpp::NodeOptions & options)
        : Node("odom_publisher", options)
    {
        // ---- 参数声明（可在 launch 中覆盖）----
        wheel_radius_     = this->declare_parameter("wheel_radius", 0.125);
        wheel_separation_ = this->declare_parameter("wheel_separation", 0.76);
        publish_tf_       = this->declare_parameter("publish_tf", false);  // 默认不发布 TF

        // ---- 发布器 ----
        odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("/wheel_odom", 10);

        joint_state_publisher_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

        // ---- TF 广播：odom -> base_link ----
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // ---- 订阅 cmd_vel ----
        cmd_vel_subscriber_ =
            create_subscription<geometry_msgs::msg::Twist>(
                "/cmd_vel",
                10,
                std::bind(&OdomPublisher::cmd_vel_callback, this, std::placeholders::_1));

        // ---- 定时器 ----
        timer_ = create_wall_timer(20ms, std::bind(&OdomPublisher::timer_callback, this));

        // ---- 状态初始化 ----
        x_ = 0.0;
        y_ = 0.0;
        yaw_ = 0.0;
        linear_vel_ = 0.0;
        angular_vel_ = 0.0;
        left_wheel_pos_ = 0.0;
        right_wheel_pos_ = 0.0;

        last_time_ = now();

        RCLCPP_INFO(this->get_logger(),
            "OdomPublisher started: wheel_radius=%.3fm, wheel_separation=%.3fm",
            wheel_radius_, wheel_separation_);
    }

    void OdomPublisher::cmd_vel_callback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        linear_vel_  = msg->linear.x;
        angular_vel_ = msg->angular.z;
    }

    void OdomPublisher::timer_callback()
    {
        auto current_time = now();
        double dt = (current_time - last_time_).seconds();
        if (dt <= 0.0) dt = 1e-6;
        last_time_ = current_time;

        // ===== 1. 更新机器人位姿 =====
        x_   += linear_vel_ * std::cos(yaw_) * dt;
        y_   += linear_vel_ * std::sin(yaw_) * dt;
        yaw_ += angular_vel_ * dt;

        // ===== 2. 差分驱动：计算左右轮角速度 =====
        // v_r = v + w*L/2    v_l = v - w*L/2
        // wheel_ang_vel = v_wheel / wheel_radius
        double v_right = linear_vel_ + angular_vel_ * wheel_separation_ / 2.0;
        double v_left  = linear_vel_ - angular_vel_ * wheel_separation_ / 2.0;
        double right_wheel_vel = v_right / wheel_radius_;  // rad/s
        double left_wheel_vel  = v_left  / wheel_radius_;  // rad/s

        // 累计车轮转角（RViz 用这个角度显示轮子"转"）
        left_wheel_pos_  += left_wheel_vel  * dt;
        right_wheel_pos_ += right_wheel_vel * dt;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw_);

        // ===== 3. 发布 Odometry =====
        nav_msgs::msg::Odometry odom;
        odom.header.stamp    = current_time;
        odom.header.frame_id = "odom";
        odom.child_frame_id  = "base_link";

        odom.pose.pose.position.x = x_;
        odom.pose.pose.position.y = y_;
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        odom.twist.twist.linear.x  = linear_vel_;
        odom.twist.twist.angular.z = angular_vel_;

/*
odom.pose.pose       ← 位姿（位置 + 姿态）：我"在哪里"
  └─ position.x/y/z  ← 世界坐标系下的位置
  └─ orientation     ← 四元数姿态

odom.twist.twist     ← 速度（线速度 + 角速度）：我"动得有多快"
  └─ linear.x/y/z    ← 机器人坐标系下的线速度
          │
          └─ **linear.x = vx**  ← 前后方向速度
          └─ **linear.y = vy**  ← 左右方向速度（差分机器人=0）
          └─ **linear.z = vz**  ← 上下方向速度（=0）

  └─ angular.x/y/z   ← 机器人坐标系下的角速度
          │
          └─ angular.x = vroll  (绕x轴翻滚，通常=0)
          └─ angular.y = vpitch (绕y轴俯仰，通常=0)
          └─ angular.z = vyaw   (绕z轴旋转 → 转向角速度)
*/



        // ============ 关键：covariance 设置 ============
        //
        // 目标：x,y 完全信任 odom；yaw 完全不信任（让它来自 IMU）
        //
        // pose.covariance 是 6x6 矩阵 [x, y, z, roll, pitch, yaw]
        // 对角线设小值 = 可信；大值 = 不可信
        //
        // 索引：  0=x  1=y  2=z  3=roll  4=pitch  5=yaw
        odom.pose.covariance[0]  = 0.01;   // x     信任
        odom.pose.covariance[7]  = 0.01;   // y     信任
        odom.pose.covariance[14] = 1e6;    // z

        odom.pose.covariance[21] = 1e6;    // roll
        odom.pose.covariance[28] = 1e6;    // pitch
        odom.pose.covariance[35] = 1e6;    // yaw 不信任

        // ---------- twist covariance ----------
        odom.twist.covariance[0]  = 0.01;   // vx 信任 前行速度
        odom.twist.covariance[7]  = 1e6;    // vy 不使用 y 方向（横向）速度，双轮无法横行
        odom.twist.covariance[14] = 1e6;    // vz

        odom.twist.covariance[21] = 1e6;    // vroll
        odom.twist.covariance[28] = 1e6;    // vpitch
        odom.twist.covariance[35] = 1e6;    // vyaw 不信任


        odom_publisher_->publish(odom);

        if(publish_tf_) {
            // ===== 4. 发布 TF: odom -> base_link =====
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp    = current_time;
            t.header.frame_id = "odom";
            t.child_frame_id  = "base_link";
            t.transform.translation.x = x_;
            t.transform.translation.y = y_;
            t.transform.translation.z = 0.0;
            t.transform.rotation.x = q.x();
            t.transform.rotation.y = q.y();
            t.transform.rotation.z = q.z();
            t.transform.rotation.w = q.w();
            tf_broadcaster_->sendTransform(t);
        }

        // ===== 5. 发布 JointState：RViz 中轮子会转动！=====
        sensor_msgs::msg::JointState js;
        js.header.stamp    = current_time;
        js.header.frame_id = "base_link";
        js.name     = {"left_wheel_joint", "right_wheel_joint"};
        js.position = {left_wheel_pos_,   right_wheel_pos_};
        js.velocity = {left_wheel_vel,    right_wheel_vel};
        js.effort   = {0.0, 0.0};
        joint_state_publisher_->publish(js);
    }

}  // namespace avrcr_cpp_pkg

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto odom = std::make_shared<avrcr_cpp_pkg::OdomPublisher>(rclcpp::NodeOptions());
    rclcpp::spin(odom);
    rclcpp::shutdown();
    return 0;
}