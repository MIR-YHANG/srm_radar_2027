#pragma once                            // 防止头文件被重复包含

#include <cstdint>
#include <cstring>
#include "referee_serial/referee_crc.hpp"
#include "referee_serial/referee_protocol.hpp"

namespace srm_radar
{
    /* ----------------裁判系统逐字节解包状态机---------------- */
    class RefereeParser
    {
    public:
        /* ----------------最近一次解出来的5类数据---------------- */
        GameStatus game{};              // 0x0001 比赛状态
        RobotHp hp{};                   // 0x0003 血量与比分
        RobotStatus robot{};            // 0x0201 本机状态（含红/蓝ID）
        RadarMark mark{};               // 0x020C 易伤与标识位
        RadarInfo radar_info{};         // 0x020E 双倍易伤机会与装甲加固

        /* ----------------每次喂入1字节，解出完整帧返回cmd，否则返回0---------------- */
        uint16_t feed(uint8_t byte)
        {
            switch (step_)
            {
            /* ----------------状态0：等待起始字节0xA5---------------- */
            case kWaitSof:
                if (byte == kSof)
                {
                    buf_[0] = byte;
                    idx_ = 1;
                    step_ = kWaitHead;
                }
                break;

            /* ----------------状态1：收齐5字节帧头---------------- */
            case kWaitHead:
                buf_[idx_++] = byte;
                if (idx_ == sizeof(Header))
                {
                    if (calc_crc8(buf_, 4) != buf_[4])
                    {
                        uint8_t tmp[4];
                        std::memcpy(tmp, buf_ + 1, 4);  // 保留后4字节，防止真0xA5被假帧头吞掉
                        reset();
                        for (uint8_t b : tmp) { feed(b); }
                        break;
                    }
                    uint16_t len = buf_[1] | (static_cast<uint16_t>(buf_[2]) << 8);
                    total_ = len + 9;   // 整帧 = 5B头 + 2B命令 + len + 2B尾
                    if (total_ > sizeof(buf_))
                    {
                        reset();        // 长度超限防数组越界
                        break;
                    }
                    step_ = kWaitBody;
                }
                break;

            /* ----------------状态2：收齐命令码、数据与CRC16---------------- */
            case kWaitBody:
                buf_[idx_++] = byte;
                if (idx_ == total_)
                {
                    uint16_t got_crc = buf_[total_ - 2] | (static_cast<uint16_t>(buf_[total_ - 1]) << 8);
                    uint16_t cmd = 0;
                    if (calc_crc16(buf_, total_ - 2) == got_crc)
                    {
                        cmd = dispatch();   // 整包校验通过，按cmd拷进对应结构体
                    }
                    reset();                // 不管成功还是坏包，复位准备接下一帧
                    return cmd;
                }
                break;
            }
            return 0;
        }

    private:
        /* ----------------状态机内部状态与缓冲区---------------- */
        enum Step 
        { 
            kWaitSof = 0, 
            kWaitHead = 1, 
            kWaitBody = 2 
        };

        Step step_ = kWaitSof;          // 当前状态机所处阶段
        uint8_t buf_[256]{};            // 暂存正在拼接的一帧（常规链路最大127B）
        size_t idx_ = 0;                // 已收到的字节数
        size_t total_ = 0;              // 本帧期望总字节数

        /* ----------------复位状态机准备接收下一帧---------------- */
        void reset()
        {
            step_ = kWaitSof;
            idx_ = 0;
            total_ = 0;
        }

        /* ----------------按cmd和长度拷贝到对应结构体---------------- */
        uint16_t dispatch()
        {
            uint16_t len = buf_[1] | (static_cast<uint16_t>(buf_[2]) << 8);
            uint16_t cmd = buf_[5] | (static_cast<uint16_t>(buf_[6]) << 8);
            const uint8_t* body = buf_ + 7;     // buf_[7]起为真正的data段

            if (cmd == kCmdGame && len == sizeof(GameStatus))
            {
                std::memcpy(&game, body, sizeof(GameStatus));
                return cmd;
            }
            if (cmd == kCmdHp && len == sizeof(RobotHp))
            {
                std::memcpy(&hp, body, sizeof(RobotHp));
                return cmd;
            }
            if (cmd == kCmdRobot && (len == sizeof(RobotStatus) || len == 13))
            {
                robot = RobotStatus{};
                if (len == sizeof(RobotStatus))
                {
                    std::memcpy(&robot, body, sizeof(RobotStatus));
                }
                else
                {
                    std::memcpy(&robot, body, 12);
                    robot.power_out = body[12];
                }
                return cmd;
            }
            if (cmd == kCmdMark && len == sizeof(RadarMark))
            {
                std::memcpy(&mark, body, sizeof(RadarMark));
                return cmd;
            }
            if (cmd == kCmdRadarInfo && len == sizeof(RadarInfo))
            {
                std::memcpy(&radar_info, body, sizeof(RadarInfo));
                return cmd;
            }
            return 0;                   // 其他不关心的命令码直接忽略
        }
    };
}
