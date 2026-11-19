#pragma once        // 防止头文件被重复包含

#include <cstdint>

namespace srm_radar
{
    constexpr uint8_t kSof = 0xA5;       // 帧头标识符
    constexpr uint16_t kCmdMap = 0x0305;  // 小地图接收雷达坐标命令

    #pragma pack(push, 1)                // 设置结构体按1字节对齐

    struct Header
    {
        uint8_t sof = kSof;          // 帧头 5字节
        uint16_t len = 0;            // 数据长度
        uint8_t seq = 0;            // 序列号
        uint8_t crc8 = 0;            // CRC8校验码
    };

    struct Pos                         // 一台车的坐标，单位cm，4字节
    {
        uint16_t x = 0;                // x坐标
        uint16_t y = 0;                // y坐标
    };

    struct MapData
    {
        Pos enemy[6];                   // 敌方车辆编号
        Pos ally[6];                    // 己方车辆编号
    };

    struct MapFrame                     // 完整的数据帧
    {
        Header head{};                // 帧头
        uint16_t cmd = kCmdMap;       // 命令字
        MapData data{};
        uint16_t crc16 = 0;           // CRC16校验码
    };

    #pragma pack(pop);                 // 恢复默认对齐方式

static_assert(sizeof(Header) == 5, "Header must be 5 bytes");
static_assert(sizeof(MapData) == 48, "MapData must be 48 bytes");
static_assert(sizeof(MapFrame) == 57, "MapFrame must be 57 bytes");
}