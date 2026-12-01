#include "lidar_n10.hpp"
#include <iostream>
#include "serial.hpp"
#include <cmath>

struct LidarN10Struct lidarN10Frane;

static Callback lidar_n10_cb;
void lidarN10SetCallback(Callback cb) {
    lidar_n10_cb = std::move(cb);//move不拷贝
}
 
//uint8_t* p8 = reinterpret_cast<uint8_t*>(p32);
void lidarN10Init() {   
    lidarN10Frane.state = LidarState::STAGE_H1;
    lidarN10Frane.p_dist = reinterpret_cast<uint8_t*>(&lidarN10Frane.dist);
    lidarN10Frane.p_speed = reinterpret_cast<uint8_t*>(&lidarN10Frane.speed);
    lidarN10Frane.p_start_angle = reinterpret_cast<uint8_t*>(&lidarN10Frane.start_angle);
    lidarN10Frane.p_stop_angle = reinterpret_cast<uint8_t*>(&lidarN10Frane.stop_angle);
}

LidarState lidarN10Parse(uint8_t* dataBuf, size_t len) {
    if(len<=0)return LidarState::STAGE_ERROR;
    for(size_t i=0; i<len; i++) {
        switch(lidarN10Frane.state) {
            case LidarState::STAGE_FINISH:
            case LidarState::STAGE_H1:{
                if(dataBuf[i]==0xA5) {
                    lidarN10Frane.crc = 0;
                    lidarN10Frane.write_index = 0;
                    lidarN10Frane.state = LidarState::STAGE_H2;
                }
            } break;
            case LidarState::STAGE_H2:{
                if(dataBuf[i]==0x5A) {
                    lidarN10Frane.state = LidarState::STAGE_LEN;
                } else lidarN10Frane.state = LidarState::STAGE_H1;
            } break;
            case LidarState::STAGE_LEN:{
                lidarN10Frane.data_len = dataBuf[i];
                //std::cout << "读取到 " << lidarN10Frane.data_len << " 字节 "<< std::endl;
                if(lidarN10Frane.data_len!=58) {
                    std::cout << "lidarN10Frane.data_len(%d)!=58" << lidarN10Frane.data_len << std::endl;
                    lidarN10Frane.state = LidarState::STAGE_H1;
                } else lidarN10Frane.state = LidarState::STAGE_SPEED_H;
                //return true;
            } break;
            case LidarState::STAGE_SPEED_H:{
                lidarN10Frane.p_speed[1] = dataBuf[i];
                lidarN10Frane.state = LidarState::STAGE_SPEED_L;
            } break;
            case LidarState::STAGE_SPEED_L:{
                lidarN10Frane.p_speed[0] = dataBuf[i];
                lidarN10Frane.state = LidarState::STAGE_START_ANGLE_H;
            } break;
            case LidarState::STAGE_START_ANGLE_H:{
                lidarN10Frane.p_start_angle[1] = dataBuf[i];
                lidarN10Frane.state = LidarState::STAGE_START_ANGLE_L;
            } break;
            case LidarState::STAGE_START_ANGLE_L:{
                lidarN10Frane.p_start_angle[0] = dataBuf[i];
                if(lidarN10Frane.start_angle>lidarN10Frane.stop_angle)
                    lidarN10Frane.angle_diff = lidarN10Frane.start_angle-lidarN10Frane.stop_angle;
                lidarN10Frane.state = LidarState::STAGE_DISTANCE_H;
                lidarN10Frane.points_index = 0;
                lidarN10Frane.dist_index = 0;
            } break;
            case LidarState::STAGE_DISTANCE_H:{
                lidarN10Frane.p_dist[lidarN10Frane.dist_index+1] = dataBuf[i];
                lidarN10Frane.state = LidarState::STAGE_DISTANCE_L;
            } break;
            case LidarState::STAGE_DISTANCE_L:{
                lidarN10Frane.p_dist[lidarN10Frane.dist_index] = dataBuf[i];
                lidarN10Frane.dist_index += 2;
                lidarN10Frane.state = LidarState::STAGE_PEAK;
            } break;
            case LidarState::STAGE_PEAK:{
                lidarN10Frane.peak[lidarN10Frane.points_index++] = dataBuf[i];
                if(lidarN10Frane.points_index>=LIDAR_FRAME_POINTS)
                    lidarN10Frane.state = LidarState::STAGE_STOP_ANGLE_H;
                else lidarN10Frane.state = LidarState::STAGE_DISTANCE_H;
                
            } break;
            case LidarState::STAGE_STOP_ANGLE_H:{
                lidarN10Frane.p_stop_angle[1] = dataBuf[i];
                lidarN10Frane.state = LidarState::STAGE_STOP_ANGLE_L;
            } break;
            case LidarState::STAGE_STOP_ANGLE_L:{
                lidarN10Frane.p_stop_angle[0] = dataBuf[i];
                lidarN10Frane.state = LidarState::STAGE_CRC;
            } break;
            case LidarState::STAGE_CRC:{
                if(lidarN10Frane.crc == dataBuf[i]) {
                    lidarN10Frane.angle_max = (lidarN10Frane.stop_angle)*0.01* M_PI / 180.0;
                    lidarN10Frane.angle_min = (lidarN10Frane.start_angle)*0.01* M_PI / 180.0;
                    lidarN10Frane.angle_increment = lidarN10Frane.angle_diff *0.01* M_PI / 180.0;
                    lidarN10Frane.num_points = lidarN10Frane.points_index;
                    if(lidar_n10_cb) {
                        lidar_n10_cb(lidarN10Frane);
                    }

                    //return true;

                    //std::cout << "angle_max: " << lidarN10Frane.angle_max << " increment: " << lidarN10Frane.angle_increment << 
                    //    " angle_min: " << lidarN10Frane.angle_min << " num_points: " << lidarN10Frane.num_points << std::endl;
                    //std::cout << "Start: " << lidarN10Frane.start_angle << " Stop:" << lidarN10Frane.stop_angle 
                    //        << " Diff: " << lidarN10Frane.angle_diff << std::endl;
                    lidarN10Frane.state = LidarState::STAGE_FINISH;
                } else {
                    std::cout << "CRC " << (int)lidarN10Frane.crc << " " << (int)dataBuf[i]<< std::endl;
                    lidarN10Frane.state = LidarState::STAGE_H1;
                } 
                
            } break;
            default: lidarN10Frane.state = LidarState::STAGE_H1;
                break;
        }
        if(lidarN10Frane.write_index<LIDAR_N10_DATA_SIZE) {
            lidarN10Frane.data[lidarN10Frane.write_index++] = dataBuf[i];
            if(lidarN10Frane.write_index == LIDAR_N10_DATA_SIZE) {
            }
            lidarN10Frane.crc += dataBuf[i];
        }
    }
    return lidarN10Frane.state;
}
bool lidarN10Ctrl(int val) {
    if(val<0)return false;
    return true;
}



// ========== 完整指令帧（固定 128 字节，根据实际长度调整） ==========
// 停转指令帧（控制字节 = 0x00）
static const uint8_t MOTOR_STOP_FRAME[] = {
    0xA5, 0x5A, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x01, 0x00, 0xFA, 0xFB   // 控制字节 = 0x00（停转）
};

// 启动指令帧（控制字节 = 0x01）
static const uint8_t MOTOR_START_FRAME[] = {
    0xA5, 0x5A, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x01, 0x01, 0xFA, 0xFB   // 控制字节 = 0x01（启动）
};

// ========== 通用发送函数 ==========
int lidarN10Ctrl(int serial_fd, MotorCommand cmd) {
    const uint8_t *frame;
    size_t len;

    if (cmd == MotorCommand::STOP) {
        frame = MOTOR_STOP_FRAME;
        len   = sizeof(MOTOR_STOP_FRAME);
    } else {
        frame = MOTOR_START_FRAME;
        len   = sizeof(MOTOR_START_FRAME);
    }

    if (serial_fd < 0) {
        return -1;
    }

    // write 返回实际写入字节数，失败返回 -1
    int ret = send_to_serial(serial_fd, frame, len);
    return ret;
}

