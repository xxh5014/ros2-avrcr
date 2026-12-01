#include "avrcr_cpp_pkg/imu_publisher.hpp"
#include <cmath>
#include <array>
//const std::array<double,9> ori_cov = {1e-6,0,0,0,1e-6,0,0,0,1e-6};
//const std::array<double,9> gyro_cov = {1e-7,0,0,0,1e-7,0,0,0,1e-7};
//const std::array<double,9> acc_cov = {0.01,0,0,0,0.01,0,0,0,0.01};
//
//imu.orientation_covariance = ori_cov;
//imu.angular_velocity_covariance = gyro_cov;
//imu.linear_acceleration_covariance = acc_cov;
using namespace std::chrono_literals;

namespace avrcr_cpp_pkg {
    ImuPublisher::ImuPublisher(const rclcpp::NodeOptions & options)
    : Node("imu_publisher", options), yaw_(0.0) {
        publisher_ = create_publisher<sensor_msgs::msg::Imu>(
                "/imu/data", 10);

        timer_ = create_wall_timer(20ms, std::bind( &ImuPublisher::timer_callback, this));

        RCLCPP_INFO(get_logger(), "IMU publisher started");
    }

    ImuPublisher::~ImuPublisher() {
        RCLCPP_INFO(get_logger(), "IMU publisher stopped");
    }

    void ImuPublisher::timer_callback() {
        sensor_msgs::msg::Imu imu;

        imu.header.stamp = now();
        imu.header.frame_id = "imu_link";

        //----------------------------------
        // 模拟 yaw 旋转
        //----------------------------------

        yaw_ += 0.01;

        if (yaw_ > 2.0 * M_PI) {
            yaw_ -= 2.0 * M_PI;
        }

        yaw_ = 0;

        //----------------------------------
        // 欧拉角转四元数
        //----------------------------------

        double cy = cos(yaw_ * 0.5);
        double sy = sin(yaw_ * 0.5);

        imu.orientation.w = cy;
        imu.orientation.x = 0.0;
        imu.orientation.y = 0.0;
        imu.orientation.z = sy;

        //----------------------------------
        // 陀螺仪(rad/s)
        //----------------------------------

        imu.angular_velocity.x = 0.0;
        imu.angular_velocity.y = 0.0;
        imu.angular_velocity.z = 1.0;

        //----------------------------------
        // 加速度(m/s²)
        //----------------------------------

        imu.linear_acceleration.x = 0.0;
        imu.linear_acceleration.y = 0.0;
        imu.linear_acceleration.z = 9.81;

        // 姿态：极小方差，完全信任IMU roll/pitch/yaw
        imu.orientation_covariance = {1e-6, 0, 0,
                                    0, 1e-6, 0,
                                    0, 0, 1e-6};
        // 陀螺仪角速度高可信
        imu.angular_velocity_covariance = {1e-7, 0, 0,
                                        0, 1e-7, 0,
                                        0, 0, 1e-7};
        // 加速度仅用来水平校准姿态，不参与XY定位，正常噪声即可
        imu.linear_acceleration_covariance = {0.01, 0, 0,
                                            0, 0.01, 0,
                                            0, 0, 0.01};

        publisher_->publish(imu);
    }

}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<avrcr_cpp_pkg::ImuPublisher>());
    rclcpp::shutdown();

    return 0;
}

