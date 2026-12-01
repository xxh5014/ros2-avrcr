#ifndef IMU_PUBLISHER_HPP
#define IMU_PUBLISHER_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
//sensor_msgs::msg::Imu imu;
//
//imu.orientation.w = q0;
//imu.orientation.x = q1;
//imu.orientation.y = q2;
//imu.orientation.z = q3;
//
//imu.angular_velocity.x = mpu6500_s.fgx;
//imu.angular_velocity.y = mpu6500_s.fgy;
//imu.angular_velocity.z = mpu6500_s.fgz;
//
//imu.linear_acceleration.x = mpu6500_s.fax * 9.80665f;
//imu.linear_acceleration.y = mpu6500_s.fay * 9.80665f;
//imu.linear_acceleration.z = mpu6500_s.faz * 9.80665f;


namespace avrcr_cpp_pkg {

    class ImuPublisher : public rclcpp::Node {
        public:
            explicit ImuPublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
            ~ImuPublisher();

        private:
            void timer_callback();

            rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
            rclcpp::TimerBase::SharedPtr timer_;
            double yaw_;
    };

} // namespace avrcr_cpp_pkg

#endif