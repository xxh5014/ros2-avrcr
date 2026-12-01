
#ifndef SERIAL_HPP
#define SERIAL_HPP

#include <cstddef>
#include <cstdint>
/**
 * @brief 打开串口并配置参数（8数据位，1停止位，无校验，非阻塞）
 * @param port_name 串口设备路径，如 "/dev/ttyUSB0"
 * @param baud_rate 波特率（当前硬编码为 115200，TODO：改为动态配置）
 * @return 成功返回文件描述符（>=0），失败返回 -1
 */
int open_serial_port(const char* port_name, int baud_rate);

/**
 * @brief 从串口读取数据
 * @param fd 串口文件描述符（由 open_serial_port 返回）
 */
int read_from_serial(int fd, uint8_t* buffer, size_t buffer_len);

/**
 * @brief 向串口发送数据
 * @param fd 串口文件描述符
 * @param data 要发送的数据指针
 * @param len 数据长度（字节数）
 */
int send_to_serial(int fd, const uint8_t* data, size_t len);

#endif // SERIAL_HPP