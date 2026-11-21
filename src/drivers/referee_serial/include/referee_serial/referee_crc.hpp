#pragma once                            // 防止头文件被重复包含

#include <cstdint>
#include <cstddef>
#include "referee_serial/referee_protocol.hpp"

namespace srm_radar
{
    /* -----------------计算crc8(官方算法)-------------------- */
    inline uint8_t calc_crc8(const uint8_t* buf, size_t len)
    {
        uint8_t crc = 0xFF;             // 官方规定的CRC8初始值
        for (size_t i = 0; i < len; ++i)        // 逐字节计算
        {
            crc ^= buf[i];              // 当前字节与crc异或
            for (uint8_t j = 0; j < 8; ++j)     // 逐位处理8个bit
            {
                if (crc & 1)            // 最低位为1时右移并异或多项式
                {
                    crc = (crc >> 1) ^ 0x8C;    // 0x8C为官方多项式0x31镜像反转值
                }
                else
                {
                    crc = crc >> 1;     // 最低位为0时直接右移
                }
            }
        }
        return crc;
    }

    /* -----------------计算crc16(官方算法)-------------------- */
    inline uint16_t calc_crc16(const uint8_t* buf, size_t len)
    {
        uint16_t crc = 0xFFFF;          // 官方规定的CRC16初始值
        for (size_t i = 0; i < len; ++i)        // 逐字节计算
        {
            crc ^= buf[i];              // 当前字节与crc异或
            for (uint8_t j = 0; j < 8; ++j)     // 逐位处理8个bit
            {
                if (crc & 1)            // 最低位为1时右移并异或多项式
                {
                    crc = (crc >> 1) ^ 0x8408;  // 0x8408为官方多项式0x1021镜像反转值
                }
                else
                {
                    crc = crc >> 1;     // 最低位为0时直接右移
                }
            }
        }
        return crc;
    }

    /* ----------------把坐标打包成57字节的0x0305帧------------------ */
    inline MapFrame pack_map(MapData data, uint8_t seq)
    {
        /* --------下标1(2号车)和下标4(5号车)为官方保留位，清零-------- */
        data.enemy[1] = {0, 0};
        data.enemy[4] = {0, 0};
        data.ally[1] = {0, 0};
        data.ally[4] = {0, 0};

        /* ----------------填充帧头、命令码和数据段---------------- */
        MapFrame f{};
        f.head.sof = kSof;              // 起始字节0xA5
        f.head.len = sizeof(MapData);   // 数据段固定48字节
        f.head.seq = seq;               // 写入包序号
        f.cmd = kCmdMap;                // 命令字0x0305
        f.data = data;                  // 写入双方坐标数据

        /* ----------------计算帧头CRC8和整包CRC16---------------- */
        const auto* raw = reinterpret_cast<const uint8_t*>(&f); // 把结构体首地址转为只读字节指针
        f.head.crc8 = calc_crc8(raw, 4);                        // 校验帧头前4字节：sof + len + seq
        f.crc16 = calc_crc16(raw, sizeof(MapFrame) - 2);        // 校验前55字节：帧头 + 命令字 + 数据段
        return f;                       // 返回打包好的57字节数据帧
    }

    /* ----------------把雷达自主决策打包成28字节的0x0301帧---------------- */
    inline RadarCmdFrame pack_radar_cmd(RadarCmd data, uint8_t seq)
    {
        /* ----------------填充帧头、命令码和数据段---------------- */
        RadarCmdFrame f{};
        f.head.sof = kSof;              // 起始字节0xA5
        f.head.len = sizeof(RadarCmd);  // 数据段固定19字节
        f.head.seq = seq;               // 写入包序号
        f.cmd = kCmdInteract;           // 外层命令字0x0301
        f.data = data;                  // 写入19字节交互头与技能指令

        /* ----------------计算帧头CRC8和整包CRC16---------------- */
        const auto* raw = reinterpret_cast<const uint8_t*>(&f); // 把结构体首地址转为只读字节指针
        f.head.crc8 = calc_crc8(raw, 4);                        // 校验帧头前4字节：sof + len + seq
        f.crc16 = calc_crc16(raw, sizeof(RadarCmdFrame) - 2);   // 校验前26字节：帧头 + 命令字 + 数据段
        return f;                       // 返回打包好的28字节数据帧
    }
}