#include "avrcr_cpp_pkg/lidar_publisher.hpp"
#include <chrono>
#include <cmath>
#include <unistd.h>   // close()
#include "User/serial.hpp"
#include "User/lidar_n10.hpp"  // lidarN10Parse

using namespace std::chrono_literals;

namespace avrcr_cpp_pkg {
    LidarPublisher::LidarPublisher(const rclcpp::NodeOptions & options)
        : Node("lidar_publisher", options), count_(0), serial_fd_(0), ranges_size_(1)
    {
        rclcpp::QoS qos_profile(10);
        qos_profile.reliability(rclcpp::ReliabilityPolicy::Reliable);
        qos_profile.durability(rclcpp::DurabilityPolicy::Volatile);
        publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", qos_profile);
        RCLCPP_INFO(this->get_logger(), "Lidar publisher node started.");

        message_ = sensor_msgs::msg::LaserScan();
        message_.header.frame_id = "laser_link";
        message_.range_min = 0.12;
        message_.range_max = 12.0;
        // 打开串口
        serial_fd_ = open_serial_port("/dev/ttyACM0", 230400);
        if (serial_fd_ < 0) {
            serial_fd_ = open_serial_port("/dev/ttyACM1", 230400);
            if (serial_fd_ < 0) {
                RCLCPP_ERROR(this->get_logger(), "Failed to open serial port");
                return;
            }
        }
        lidarN10Init();
        
        // 注册回调：每当 CRC 校验成功，解析到一帧完整数据时触发
        lidarN10SetCallback([this](const LidarN10Struct& data) {
            pushPoints(data.angle_min, data.num_points,
                       const_cast<uint16_t*>(data.dist),
                       data.angle_max, data.angle_increment);
        });
        
        timer_ = create_wall_timer(100ms, std::bind( &LidarPublisher::timer10hz_callback, this));
        
        serial_thread_ = std::thread(&LidarPublisher::serialThread, this);
    }

    LidarPublisher::~LidarPublisher() {
        if (serial_thread_.joinable())
            serial_thread_.join();
        if (serial_fd_ >= 0) {
            close(serial_fd_);
            RCLCPP_INFO(this->get_logger(), "Serial port closed");
        }
        RCLCPP_INFO(this->get_logger(), "Lidar publisher node stopped.");
    }
    //num_points_all = 360➗0.91 = 395.6 + 0.5f ≈ 396, 0.91*395 = 359.45<360✅，0.91*396=360.36❌
    bool LidarPublisher::pushPoints(double angle_start, int num_points_frame, uint16_t *points_dist, double angle_stop, float diff) {
        if (num_points_frame < 2)
            return false;

        float max_angle = 2*M_PI;

        
        float span = angle_stop-angle_start;
        if(span<0) {
            span += max_angle;
        }
        span /= (num_points_frame-1);

        span_sum_ += span;
        if(span_buf_size_<SAMPLING_NUM) {
            span_buf_size_++;
        } else {
            span_sum_ -= span_buf_[span_buf_index_];
        }
        span_buf_[span_buf_index_++] = span;
        if(span_buf_index_>=span_buf_size_) span_buf_index_ = 0;
         

        span = span_sum_/span_buf_size_;//span_sum_ / span_buf_size_;
        span = 0.016755160819;

        message_.angle_increment = span;

        size_t num_points_all = static_cast<size_t>(max_angle / span + 0.5);
        //RCLCPP_INFO(this->get_logger(), "num_points_all: %zu，span: %f，num_points_frame: %d", num_points_all, span, num_points_frame);
        if(num_points_all>message_.ranges.size())
            message_.ranges.resize(num_points_all);
        message_.angle_min = 0;
        message_.angle_max = message_.angle_min + (num_points_all - 1) * message_.angle_increment;;

        int index = static_cast<int>(angle_start/span + 0.5f);

        double inc_angle = angle_start;
        for (int i = 0; i < num_points_frame; ++i) {
            if(index>=num_points_all) index = 0;
            message_.ranges[index++] = points_dist[i]/1000.0f;
            //RCLCPP_INFO(this->get_logger(), "index: %d", index);
        }
        get_data_ = true;

        //message_.header.stamp = this->get_clock()->now();
        //publisher_->publish(message_);
        
        //RCLCPP_INFO(this->get_logger(), "span: %f , num_points_all: %zu", span, num_points_all);
        return true; // 1.6 协议
    }
    void LidarPublisher::timer10hz_callback() {
        if(!get_data_) return;
        message_.header.stamp = this->now();
        message_.scan_time = 0.1;
        message_.time_increment = message_.scan_time / message_.ranges.size();

        //RCLCPP_INFO(this->get_logger(), "Publishing laser scan finish");
        publisher_->publish(message_);
        //std::fill(message_.ranges.begin(),
        //  message_.ranges.end(),
        //  std::numeric_limits<float>::infinity());
    }
    void LidarPublisher::serialThread() {
        if(serial_fd_ >= 0) {
            uint8_t buffer[256];
            while(rclcpp::ok()) {
                int bytes_read = read_from_serial(serial_fd_, buffer, sizeof(buffer));
                if(bytes_read>0) {
                    LidarState ret = lidarN10Parse(buffer, bytes_read);
                    //if(ret != LidarState::STAGE_FINISH)
                    //    pushPoints(lidarN10Frane.angle_min, lidarN10Frane.num_points, lidarN10Frane.dist, lidarN10Frane.angle_max, lidarN10Frane.angle_increment);

                            /*
                    auto message = sensor_msgs::msg::LaserScan();
                    message.header.stamp = this->get_clock()->now();
                    message.header.frame_id = "laser_link";
                    
                    // 设置激光参数
                    message.angle_min = lidarN10Frane.angle_min;
                    message.angle_max = lidarN10Frane.angle_max;
                    message.angle_increment = lidarN10Frane.angle_increment;
                    message.range_min = 0.12;
                    message.range_max = 12.0;
                    
                    message.ranges.resize(lidarN10Frane.num_points);
                    for (int i = 0; i < lidarN10Frane.num_points; ++i) {
                        message.ranges[i] = lidarN10Frane.dist[i]/1000.0;//2.0 + sin(i * 0.01) * 2.0;
                        //RCLCPP_INFO(this->get_logger(), "ranges[%d]: %f", i, message.ranges[i]);
                    }
                    
                    publisher_->publish(message);*/
                }
            }
            //RCLCPP_INFO(this->get_logger(), "Publishing laser scan #%zu, bytes_read: %d", count_, bytes_read);
        }

        //
    }

}  // namespace avrcr_cpp_pkg

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<avrcr_cpp_pkg::LidarPublisher>());
    rclcpp::shutdown();
    return 0;
}