#include <fcntl.h>   // open
#include <unistd.h>  // read, write, close
#include <termios.h> // 串口配置结构体
#include <cstring>
#include <iostream>
#include <errno.h>
#include "serial.hpp"

int open_serial_port(const char* port_name, int baud_rate) {
    // 1. 打开串口设备
    // O_RDWR: 读写模式; O_NOCTTY: 不成为控制终端; O_NONBLOCK: 非阻塞打开
    int fd = open(port_name, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        std::cerr << "打开串口 " << port_name << " 失败: " << strerror(errno) << std::endl;
        return -1;
    }

    // 2. 配置串口属性 (struct termios)
    struct termios options;
    // 获取当前配置
    tcgetattr(fd, &options);

    // 设置波特率 (例如 115200)
    speed_t speed;
    switch (baud_rate) {
        case 9600:
            speed = B9600;
            break;
        case 19200:
            speed = B19200;
            break;
        case 38400:
            speed = B38400;
            break;
        case 57600:
            speed = B57600;
            break;
        case 115200:
            speed = B115200;
            break;
        case 230400:
            speed = B230400;
            break;
        default:
            speed = B115200;
            break;
    }

    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);

    // 控制模式标志 (c_cflag)
    options.c_cflag |= (CLOCAL | CREAD); // 启用接收器和本地模式
    options.c_cflag &= ~CSIZE;           // 清除数据位设置
    options.c_cflag |= CS8;              // 设置数据位为 8 位
    options.c_cflag &= ~PARENB;          // 禁用奇偶校验
    options.c_cflag &= ~CSTOPB;          // 设置停止位为 1 位
    options.c_cflag &= ~CRTSCTS;         // 禁用硬件流控

    // 本地模式标志 (c_lflag) - 禁用回显和行处理，用于原始数据
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    
    // 输入模式标志 (c_iflag) - 禁用软件流控和特殊处理
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_iflag &= ~(INLCR | ICRNL | IGNCR); // 禁用换行符转换

    // 输出模式标志 (c_oflag) - 禁用输出处理
    options.c_oflag &= ~OPOST;

    // 设置读取超时 (VMIN 和 VTIME)
    // VMIN = 0, VTIME = 10 表示非阻塞，读取时最多等待 1 秒
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 10;

    // 清空缓冲区并应用配置
    tcflush(fd, TCIOFLUSH);
    if (tcsetattr(fd, TCSANOW, &options) != 0) {
        std::cerr << "配置串口失败: " << strerror(errno) << std::endl;
        close(fd);
        return -1;
    }

    return fd;
}

// 读取数据的函数 (在ROS 2节点中可放入定时器回调)
int read_from_serial(int fd, uint8_t* buffer, size_t buffer_len) {
    //memset(buffer, 0, sizeof(buffer));
    int bytes_read = read(fd, buffer, buffer_len);
    if (bytes_read > 0) {
        // 成功读取到数据，进行解析
        //std::cout << "读取到 " << bytes_read << " 字节 "<< std::endl;
        //RCLCPP_INFO(g_logger, "Publishing laser scan #%zu", count_++);
    } else if (bytes_read < 0 && errno != EAGAIN) {
        // 非 "无数据可读" 的错误
        std::cerr << "读取错误: " << strerror(errno) << std::endl;
    }
    return bytes_read;
}

// 发送数据的函数
int send_to_serial(int fd, const uint8_t* data, size_t len) {
    int bytes_written = write(fd, data, len);
    if (bytes_written < 0) {
        std::cerr << "写入错误: " << strerror(errno) << std::endl;
    }
    // 确保数据被发送出去 (刷新缓冲区)
    tcdrain(fd);
    return bytes_written;
}
