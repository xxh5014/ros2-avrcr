#ifndef LIDAR_PUBLISHER_HPP_
#define LIDAR_PUBLISHER_HPP_

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

/*
typedef struct _sensor_msgs__msg__LaserScan
{
  std_msgs__msg__Header header;        // 时间戳、frame_id
  float angle_min;                     // 本帧最小角度(rad)
  float angle_max;                     // 本帧最大角度(rad)
  float angle_increment;              // 相邻点角度间隔(rad)
  float time_increment;               // 两点时间差
  float scan_time;                    // 一帧总扫描时间
  float range_min;                    // 雷达最小测距(m)
  float range_max;                    // 雷达最大测距(m)
  rosidl_runtime_c__float__Sequence ranges;    // 距离数组，单位m
  rosidl_runtime_c__float__Sequence intensities;// 强度数组
} sensor_msgs__msg__LaserScan;*/
namespace avrcr_cpp_pkg
{

    class LidarPublisher : public rclcpp::Node
    {
        public:
        // 构造函数
        explicit LidarPublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

        // 析构函数
        ~LidarPublisher() override;



        private:
        // 定时器回调函数，用于定期发布激光雷达数据
        void serialThread();
        bool pushPoints(double angle_start, int num_points_frame, uint16_t *points_dist, double angle_stop, float diff);

        // 发布者对象
        rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;

        // 定时器对象
        //rclcpp::TimerBase::SharedPtr timer_;
        std::thread serial_thread_;

        // 计数器
        size_t count_;
        
        // 串口文件描述符（<0 表示未打开）
        int serial_fd_;
        bool get_data_ = false;
 
        // 模拟数据用的距离值（逐步递增）
        double ranges_size_;
        sensor_msgs::msg::LaserScan message_;
        
        static constexpr size_t SAMPLING_NUM = 3600;
        std::array<float, SAMPLING_NUM> span_buf_;
        int span_buf_size_ = 0;
        int span_buf_index_ = 0;
        double span_sum_ = 0;

        double last_angle_ = 0;
        void timer10hz_callback();
        rclcpp::TimerBase::SharedPtr timer_;
    };

}  // namespace avrcr_cpp_pkg

#endif  //LIDAR_PUBLISHER_HPP_