#pragma once        // 防止头文件被重复包含

#include <cstdint>

namespace srm_radar
{
    constexpr uint8_t kSof = 0xA5;       // 帧头标识符
    constexpr uint16_t kCmdMap = 0x0305;  // 小地图接收雷达坐标命令

    #pragma pack(push, 1)                // 设置结构体按1字节对齐

    struct Header                       // 通用帧头，共5字节
    {
        uint8_t sof = kSof;             // 起始字节，固定0xA5
        uint16_t len = 0;               // 数据段长度
        uint8_t seq = 0;                // 包序号（0~255循环）
        uint8_t crc8 = 0;               // 帧头前4字节的CRC8校验码
    };

    struct Pos                          // 一台车的坐标，单位cm，4字节
    {
        uint16_t x = 0;                 // x坐标
        uint16_t y = 0;                 // y坐标
    };

    struct MapData                      // 0x0305数据段，共48字节
    {
        Pos enemy[6];                   // 敌方坐标，下标0~5对应1、保留、3、4、保留、7号
        Pos ally[6];                    // 己方坐标，下标顺序同上
    };

    struct MapFrame                     // 完整的0x0305发送帧，共57字节
    {
        Header head{};                  // 帧头
        uint16_t cmd = kCmdMap;         // 命令字
        MapData data{};                 // 坐标数据段
        uint16_t crc16 = 0;             // CRC16校验码
    };

    #pragma pack(pop)                   // 恢复默认对齐方式

static_assert(sizeof(Header) == 5, "Header must be 5 bytes");       // 编译期检查：帧头必须为5字节
static_assert(sizeof(MapData) == 48, "MapData must be 48 bytes");   // 编译期检查：数据段必须为48字节
static_assert(sizeof(MapFrame) == 57, "MapFrame must be 57 bytes"); // 编译期检查：整帧必须为57字节
}