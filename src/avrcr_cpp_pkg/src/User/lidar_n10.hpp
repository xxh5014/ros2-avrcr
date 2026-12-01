#ifndef LIDAR_N10_HPP
#define LIDAR_N10_HPP

#include <vector>
#include <cstdint>
#include <functional>

enum class MotorCommand : uint8_t {
    STOP  = 0x00,
    START = 0x01
};

#define LIDAR_N10_DATA_SIZE 58
#define LIDAR_FRAME_POINTS 16

enum class LidarState {
    STAGE_FINISH = 0,
    STAGE_H1,
    STAGE_H2,
    STAGE_LEN,
    STAGE_SPEED_H,
    STAGE_SPEED_L,
    STAGE_START_ANGLE_H,
    STAGE_START_ANGLE_L,
    STAGE_DISTANCE_H,
    STAGE_DISTANCE_L,
    STAGE_PEAK,
    STAGE_STOP_ANGLE_H,
    STAGE_STOP_ANGLE_L,
    STAGE_CRC,
    STAGE_ERROR,
};
// 单帧扫描数据
struct LidarN10Struct {
    double angle_min;           // 起始角度 (弧度)
    double angle_max;           // 结束角度 (弧度)
    double angle_increment;     // 角度增量 (弧度)
    std::vector<float> ranges;  // 距离数据 (米)
    std::vector<float> intensities; // 强度数据 (可选)
    double scan_time;           // 扫描时间 (秒)
    double time_increment;      // 点间时间增量 (秒)
    float range_min;            // 最小测距 (米)
    float range_max;            // 最大测距 (米)
    int write_index;
    int frame_index;

    //
    int points_index;
    size_t  num_points;
    LidarState state;
    size_t data_len;
    uint16_t angle_diff;
    uint16_t speed;
    uint8_t *p_speed;
    uint16_t start_angle;
    uint8_t *p_start_angle;
    uint8_t *p_dist;
    uint16_t dist_index;
    uint16_t dist[LIDAR_FRAME_POINTS];
    uint8_t peak[LIDAR_FRAME_POINTS];
    uint8_t data[LIDAR_N10_DATA_SIZE];
    uint16_t stop_angle;
    uint8_t *p_stop_angle;
    uint8_t crc;
};
extern struct LidarN10Struct lidarN10Frane;

void lidarN10Init();
LidarState lidarN10Parse(uint8_t* dataBuf, size_t len);
int lidarN10Ctrl(int serial_fd, MotorCommand cmd);


using Callback = std::function<void(const LidarN10Struct&)>;
void lidarN10SetCallback(Callback cb);
#endif