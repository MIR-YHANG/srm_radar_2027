#pragma once        // 防止头文件被重复包含

#include <cstdint>

namespace srm_radar
{
    /* ----------------帧头与命令码常量---------------- */
    constexpr uint8_t kSof = 0xA5;              // 帧头标识符
    constexpr uint16_t kCmdMap = 0x0305;        // 小地图接收雷达坐标命令（48字节）
    constexpr uint16_t kCmdGame = 0x0001;       // 比赛状态命令（11字节）
    constexpr uint16_t kCmdHp = 0x0003;         // 机器人与建筑血量命令（24字节）
    constexpr uint16_t kCmdRobot = 0x0201;      // 本机状态命令，含红/蓝雷达ID（17字节）
    constexpr uint16_t kCmdMark = 0x020C;       // 雷达标记进度位命令（2字节）
    constexpr uint16_t kCmdRadarInfo = 0x020E;  // 雷达自主决策同步命令（8字节）
    constexpr uint16_t kCmdInteract = 0x0301;   // 机器人交互数据命令
    constexpr uint16_t kSubCmdRadar = 0x0121;   // 雷达自主决策子内容ID（13字节）
    constexpr uint16_t kServerId = 0x8080;      // 裁判系统服务器接收ID

    #pragma pack(push, 1)                       // 设置结构体按1字节对齐

    /* ----------------通用帧头，共5字节---------------- */
    struct Header
    {
        uint8_t sof = kSof;             // 起始字节，固定0xA5
        uint16_t len = 0;               // 数据段长度
        uint8_t seq = 0;                // 包序号（0~255循环）
        uint8_t crc8 = 0;               // 帧头前4字节的CRC8校验码
    };

    /* ----------------单车坐标，单位cm，共4字节---------------- */
    struct Pos
    {
        uint16_t x = 0;                 // x坐标
        uint16_t y = 0;                 // y坐标
    };

    /* ----------------0x0305 双方坐标数据段，共48字节---------------- */
    struct MapData
    {
        Pos enemy[6];                   // 敌方坐标，下标0~5对应1、保留、3、4、保留、7号
        Pos ally[6];                    // 己方坐标，下标顺序同上
    };

    /* ----------------0x0305 完整发送帧，共57字节---------------- */
    struct MapFrame
    {
        Header head{};                  // 帧头
        uint16_t cmd = kCmdMap;         // 命令字
        MapData data{};                 // 坐标数据段
        uint16_t crc16 = 0;             // CRC16校验码
    };

    /* ----------------0x0001 比赛状态，共11字节---------------- */
    struct GameStatus
    {
        uint8_t info = 0;               // 低4位:比赛类型 高4位:比赛阶段(4=比赛中)
        uint16_t remain = 0;            // 当前阶段剩余时间（秒）
        uint64_t stamp = 0;             // 服务器UNIX时间戳
    };

    /* ----------------0x0003 血量与比分，共24字节---------------- */
    struct RobotHp
    {
        uint16_t ally_1 = 0;            // 己方1号重装血量
        uint16_t reserved = 0;          // 保留位
        uint16_t ally_3 = 0;            // 己方3号步兵血量
        uint16_t ally_4 = 0;            // 己方4号步兵血量
        int16_t dmg_diff = 0;           // 有符号整数：己方与对方总伤害之差
        uint16_t ally_7 = 0;            // 己方7号哨兵血量
        uint16_t r_outpost = 0;         // R前哨血量
        uint16_t ally_base = 0;         // 己方基地血量
        uint16_t b_outpost = 0;         // B前哨血量
        uint16_t enemy_base = 0;        // 对方基地血量
        uint16_t ally_ctrl = 0;         // 己方累计控制度
        uint16_t enemy_ctrl = 0;        // 对方累计控制度
    };

    /* ----------------0x0201 本机状态，共17字节---------------- */
    struct RobotStatus
    {
        uint8_t id = 0;                 // 本机ID：9=红雷达，109=蓝雷达
        uint8_t level = 0;              // 机器人等级
        uint16_t hp = 0;                // 当前血量
        uint16_t max_hp = 0;            // 血量上限
        uint16_t cool = 0;              // 热量每秒冷却值
        uint16_t heat_lim = 0;          // 热量上限
        uint16_t power_lim = 0;         // 底盘功率上限
        float speed_lim = 0.0f;         // 初速度上限（4字节float）
        uint8_t power_out = 0;          // 电源管理模块各口输出状态位
    };

    /* ----------------0x020C 雷达标记进度，共2字节---------------- */
    struct RadarMark
    {
        uint16_t bits = 0;              // bit0/2/3/5敌方易伤，bit6/8/9/11己方标识
    };

    /* ----------------0x020E 雷达自主决策同步，共8字节---------------- */
    struct RadarInfo
    {
        uint8_t vuln = 0;               // bit0-1易伤机会(0~2)，bit2对方正易伤，bit3-4加密等级，bit5可改密钥
        uint8_t armor = 0;              // bit0加固生效中，bit1-3剩余装甲加固机会
        uint16_t cx = 0;                // 加固圆心x（mm）
        uint16_t cy = 0;                // 加固圆心y（mm）
        uint16_t radius = 0;            // 加固半径（mm）
    };

    /* ----------------0x0301(子ID 0x0121) 雷达自主决策数据段，共19字节---------------- */
    struct RadarCmd
    {
        uint16_t sub_cmd = kSubCmdRadar;        // 指定任务类型
        uint16_t sender_id = 0;                 // 发送者本机ID：9=红雷达，109=蓝雷达
        uint16_t receiver_id = kServerId;       // 接收者ID，固定0x8080（服务器）
        uint8_t vuln_cmd = 0;                   // 双倍易伤触发计数（开局0，每次触发+1）
        uint8_t password_cmd = 0;               // 密钥指令：0=无操作，1=改己方密钥，2=验对方密钥
        uint8_t password[6]{};                  // 6字节ASCII码密钥（字母或数字）
        uint8_t armor_cmd = 0;                  // 装甲加固触发计数（开局0，每次触发+1）
        uint16_t cx = 0;                        // 圆形加固区域圆心x（mm）
        uint16_t cy = 0;                        // 圆形加固区域圆心y（mm）
    };

    /* ----------------0x0301(子ID 0x0121) 完整发送帧，共28字节---------------- */
    struct RadarCmdFrame
    {
        Header head{};                          // 帧头（5字节）
        uint16_t cmd = kCmdInteract;            // 命令字（固定0x0301）
        RadarCmd data{};                        // 雷达自主决策数据段（19字节）
        uint16_t crc16 = 0;                     // CRC16校验码（2字节）
    };

    #pragma pack(pop)                   // 恢复默认对齐方式

    /* ----------------编译期结构体字节数校验---------------- */
    static_assert(sizeof(Header) == 5, "Header must be 5 bytes");                       // 帧头必须为5字节
    static_assert(sizeof(MapData) == 48, "MapData must be 48 bytes");                   // 0x0305数据段必须为48字节
    static_assert(sizeof(MapFrame) == 57, "MapFrame must be 57 bytes");                 // 0x0305整帧必须为57字节
    static_assert(sizeof(GameStatus) == 11, "GameStatus must be 11 bytes");             // 0x0001必须为11字节
    static_assert(sizeof(RobotHp) == 24, "RobotHp must be 24 bytes");                   // 0x0003必须为24字节
    static_assert(sizeof(RobotStatus) == 17, "RobotStatus must be 17 bytes");           // 0x0201必须为17字节
    static_assert(sizeof(RadarMark) == 2, "RadarMark must be 2 bytes");                 // 0x020C必须为2字节
    static_assert(sizeof(RadarInfo) == 8, "RadarInfo must be 8 bytes");                 // 0x020E必须为8字节
    static_assert(sizeof(RadarCmd) == 19, "RadarCmd must be 19 bytes");                 // 0x0121数据段必须为19字节
    static_assert(sizeof(RadarCmdFrame) == 28, "RadarCmdFrame must be 28 bytes");       // 0x0121整帧必须为28字节
}