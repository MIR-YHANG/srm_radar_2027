#pragma once                            // 防止头文件被重复包含

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <fcntl.h>
#include <string>
#include <termios.h>
#include <unistd.h>

namespace srm_radar
{
    /* ----------------Linux 串口读写封装类（115200 8N1）---------------- */
    class SerialPort
    {
    public:
        /* ----------------构造、析构与禁止拷贝---------------- */
        SerialPort() = default;                                 // 使用默认构造函数
        ~SerialPort() { close_port(); }                         // 析构时自动关闭串口

        SerialPort(const SerialPort&) = delete;                 // 禁止拷贝构造，防止重复关闭同一串口
        SerialPort& operator=(const SerialPort&) = delete;      // 禁止赋值拷贝

        /* ----------------打开串口并配置为 115200 8N1 原始模式---------------- */
        bool open_port(const std::string& path)
        {
            close_port();                                       // 若已打开则先关闭旧串口
            fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK); // 可读写、非控制终端、非阻塞
            if (fd_ < 0)
            {
                return false;                                   // 打开设备失败
            }

            termios cfg{};                                      // 清零串口参数结构体
            if (::tcgetattr(fd_, &cfg) != 0)                    // 读取当前默认串口配置
            {
                close_port();
                return false;
            }

            ::cfmakeraw(&cfg);                                  // 切为纯二进制原始模式，禁止修改特殊字节
            ::cfsetispeed(&cfg, B115200);                       // 设置接收波特率为 115200
            ::cfsetospeed(&cfg, B115200);                       // 设置发送波特率为 115200

            cfg.c_cflag &= ~PARENB;                             // 关闭奇偶校验位（N）
            cfg.c_cflag &= ~CSTOPB;                             // 设为 1 位停止位（1）
            cfg.c_cflag &= ~CSIZE;                              // 清除数据位掩码
            cfg.c_cflag |= CS8;                                 // 设为 8 位数据位（8）
            cfg.c_cflag &= ~CRTSCTS;                            // 关闭硬件流控
            cfg.c_cflag |= (CREAD | CLOCAL);                    // 开启接收并忽略调制解调器状态线

            if (::tcsetattr(fd_, TCSANOW, &cfg) != 0)           // 写入配置并立即生效
            {
                close_port();
                return false;
            }

            ::tcflush(fd_, TCIOFLUSH);                          // 清空收发缓冲区残留数据
            return true;
        }

        /* ----------------关闭串口与状态查询---------------- */
        void close_port()
        {
            if (fd_ >= 0)
            {
                ::close(fd_);                                   // 释放串口文件描述符
                fd_ = -1;                                       // 重置为未打开状态
            }
        }

        bool is_open() const { return fd_ >= 0; }               // 查询串口是否已打开

        /* ----------------非阻塞发送字节流---------------- */
        ssize_t write_bytes(const uint8_t* buf, size_t len)
        {
            if (fd_ < 0) { return -1; }                         // 未打开时直接返回 -1
            return ::write(fd_, buf, len);                      // 返回实际写入字节数，出错返回 -1
        }

        /* ----------------非阻塞读取字节流---------------- */
        ssize_t read_bytes(uint8_t* buf, size_t max_len)
        {
            if (fd_ < 0) { return -1; }                         // 未打开时直接返回 -1
            ssize_t n = ::read(fd_, buf, max_len);              // 尝试从串口读取最多 max_len 字节
            if (n == 0)
            {
                return -1;                                      // read 返回 0 代表串口断开(EOF)，按出错返回 -1
            }
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            {
                return 0;                                       // 当前无新数据时属正常情况，返回 0
            }
            return n;                                           // 返回实际读到字节数，真出错返回 -1
        }

    private:
        /* ----------------串口文件描述符---------------- */
        int fd_ = -1;                                           // -1 表示串口未打开
    };
}
