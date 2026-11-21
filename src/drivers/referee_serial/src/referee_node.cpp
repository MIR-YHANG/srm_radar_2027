#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <vision_interface/msg/match_info.hpp>
#include <vision_interface/msg/radar_cmd.hpp>
#include <vision_interface/msg/radar_to_sentry.hpp>

#include "referee_serial/referee_crc.hpp"
#include "referee_serial/referee_parser.hpp"
#include "referee_serial/referee_protocol.hpp"
#include "referee_serial/referee_serial.hpp"

namespace srm_radar
{
    /* ----------------裁判系统串口 ROS2 节点---------------- */
    class RefereeNode : public rclcpp::Node
    {
    public:
        RefereeNode() : Node("referee_node")
        {
            /* ----------------读取串口参数并尝试打开串口---------------- */
            port_path_ = this->declare_parameter<std::string>("port_path", "/dev/ttyUSB0");
            if (port_.open_port(port_path_))
            {
                RCLCPP_INFO(this->get_logger(), "Serial opened: %s", port_path_.c_str());
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Waiting for serial: %s", port_path_.c_str()); // 即便没检测到串口也不会就此崩溃，后续会每秒尝试重连
            }

            /* ----------------创建话题发布者与订阅者---------------- */
            match_pub_ = this->create_publisher<vision_interface::msg::MatchInfo>("/match_info", 10); // 向外广播裁判信息
            map_sub_ = this->create_subscription<vision_interface::msg::RadarToSentry>(
                "/Radar2Sentry", rclcpp::SensorDataQoS(),   // 订阅发来的坐标
                [this](const vision_interface::msg::RadarToSentry::SharedPtr msg) { on_map(msg); }); // 每次收到消息都进入回调函数on_map
            cmd_sub_ = this->create_subscription<vision_interface::msg::RadarCmd>(
                "/radar_cmd", 10,                           // 订阅自主决策指令
                [this](const vision_interface::msg::RadarCmd::SharedPtr msg) { on_cmd(msg); });

            /* ----------------创建 200Hz 接收与 5Hz 发送定时器---------------- */
            using namespace std::chrono_literals;
            rx_timer_ = this->create_wall_timer(5ms, [this]() { on_rx(); });
            tx_timer_ = this->create_wall_timer(200ms, [this]() { on_tx(); });
        }

    private:
        /* ----------------米转厘米，四舍五入并防越界---------------- */
        static uint16_t to_cm(float meters)
        {
            if (meters <= 0.0f) { return 0; }
            if (meters >= 650.0f) { return 65000; }
            return static_cast<uint16_t>(meters * 100.0f + 0.5f);
        }

        /* ----------------米转毫米，四舍五入并防越界---------------- */
        static uint16_t to_mm(float meters)
        {
            if (meters <= 0.0f) { return 0; }
            if (meters >= 65.0f) { return 65000; }
            return static_cast<uint16_t>(meters * 1000.0f + 0.5f);
        }

        /* ----------------订阅回调：更新坐标，全都转化成厘米---------------- */
        void on_map(const vision_interface::msg::RadarToSentry::SharedPtr msg)
        {
            for (int i = 0; i < 6; ++i)
            {
                latest_map_.enemy[i].x = to_cm(msg->radar_enemy_x[i]);
                latest_map_.enemy[i].y = to_cm(msg->radar_enemy_y[i]);
                latest_map_.ally[i].x = to_cm(msg->radar_ally_x[i]);
                latest_map_.ally[i].y = to_cm(msg->radar_ally_y[i]);
            }
            has_map_ = true;
        }

        /* ----------------5Hz 发送定时器：打包 0x0305(57字节) 写入串口---------------- */
        void on_tx()
        {
            if (port_.is_open() && has_map_)
            {
                MapFrame frame = pack_map(latest_map_, seq_++);   // 把latest_map_存进MapFrame结构体并计算CRC8/CRC16
                const auto* raw = reinterpret_cast<const uint8_t*>(&frame);  // 把frame转换成字节指针，方便write
                if (port_.write_bytes(raw, sizeof(frame)) < 0)
                {
                    RCLCPP_WARN(this->get_logger(), "Serial write failed, closing port");
                    port_.close_port();
                }
            }
        }

        /* ----------------自主决策回调：组装并立即发送 0x0301(0x0121) 帧---------------- */
        void on_cmd(const vision_interface::msg::RadarCmd::SharedPtr msg)
        {
            if (port_.is_open())
            {
                bool valid_id = (parser_.robot.id == 9 || parser_.robot.id == 109);
                bool need_password = (msg->password_cmd == 1 || msg->password_cmd == 2);
                bool password_ok = (msg->password_cmd == 0 || (need_password && msg->password.size() == 6));

                if (valid_id && password_ok)
                {
                    latest_cmd_.sender_id = parser_.robot.id;
                    if (msg->trigger_vuln) { ++latest_cmd_.vuln_cmd; }

                    if (need_password)
                    {
                        latest_cmd_.password_cmd = msg->password_cmd;
                        std::memcpy(latest_cmd_.password, msg->password.data(), 6);
                    }
                    else
                    {
                        latest_cmd_.password_cmd = 0;
                    }

                    if (msg->trigger_armor)
                    {
                        ++latest_cmd_.armor_cmd;
                        latest_cmd_.cx = to_mm(msg->fortify_x);
                        latest_cmd_.cy = to_mm(msg->fortify_y);
                    }

                    RadarCmdFrame frame = pack_radar_cmd(latest_cmd_, seq_++);
                    const auto* raw = reinterpret_cast<const uint8_t*>(&frame);
                    if (port_.write_bytes(raw, sizeof(frame)) < 0)
                    {
                        RCLCPP_WARN(this->get_logger(), "Serial write failed, closing port");
                        port_.close_port();
                    }
                    else
                    {
                        RCLCPP_INFO(
                            this->get_logger(),
                            "Sent 0x0121: sender=%u vuln=%u password_cmd=%u armor=%u center=(%u,%u)mm",
                            latest_cmd_.sender_id, latest_cmd_.vuln_cmd, latest_cmd_.password_cmd,
                            latest_cmd_.armor_cmd, latest_cmd_.cx, latest_cmd_.cy);
                    }
                }
                else if (valid_id)
                {
                    RCLCPP_WARN(this->get_logger(), "Invalid password_cmd or password length (need 6 chars)");
                }
                else
                {
                    RCLCPP_WARN(this->get_logger(), "Unknown radar ID, waiting for 0x0201");
                }
            }
        }

        /* ----------------200Hz 接收定时器：非阻塞读串口并喂入状态机---------------- */
        void on_rx()
        {
            if (port_.is_open() == false)
            {
                /* ----------------每200次(约1秒)自动尝试重连串口---------------- */
                if (++retry_cnt_ >= 200)
                {
                    retry_cnt_ = 0;
                    if (port_.open_port(port_path_))
                    {
                        RCLCPP_INFO(this->get_logger(), "Serial reconnected: %s", port_path_.c_str());
                    }
                }
                return;
            }

            uint8_t buf[256]{};
            ssize_t n = port_.read_bytes(buf, sizeof(buf));
            if (n < 0)
            {
                RCLCPP_WARN(this->get_logger(), "Serial read error, closing port");
                port_.close_port();
                return;
            }

            bool updated = false;
            for (ssize_t i = 0; i < n; ++i)
            {
                if (parser_.feed(buf[i]) > 0)
                {
                    updated = true;
                }
            }

            if (updated)
            {
                publish_match_info();
            }
        }

        /* ----------------汇总解出的裁判状态并发布到 /match_info---------------- */
        void publish_match_info()
        {
            vision_interface::msg::MatchInfo msg{};

            /* ----------------0x0201 本机ID：9=红方(2)，109=蓝方(0)---------------- */
            if (parser_.robot.id == 9) { msg.self_color = 2; }
            else if (parser_.robot.id == 109) { msg.self_color = 0; }
            else { msg.self_color = -1; }

            /* ----------------0x0001 比赛剩余时间（秒）---------------- */
            msg.match_time = static_cast<int16_t>(parser_.game.remain);

            /* ----------------0x020C 敌方易伤标记位（bit0~5）---------------- */
            for (int i = 0; i < 6; ++i)
            {
                msg.marks[i] = static_cast<uint8_t>((parser_.mark.bits >> i) & 1U);
            }

            /* ----------------0x020E 双倍易伤剩余机会数（bit0~1）---------------- */
            msg.ultimate = static_cast<uint8_t>(parser_.radar_info.vuln & 0x03U);

            match_pub_->publish(msg);
        }

        /* ----------------串口设备与协议状态机成员---------------- */
        std::string port_path_;         // 串口设备路径（默认 /dev/ttyUSB0）
        SerialPort port_;               // Linux 串口底层读写类
        RefereeParser parser_;          // 逐字节解包状态机

        /* ----------------发送缓存与ROS2通信句柄---------------- */
        MapData latest_map_{};          // 最新一帧双方坐标（单位cm）
        RadarCmd latest_cmd_{};         // 最新一帧自主决策缓存（保持计数递增不回退）
        bool has_map_ = false;          // 是否已收到过融合坐标
        uint8_t seq_ = 0;               // 发送帧包序号（0~255循环）
        int retry_cnt_ = 0;             // 断线重连计数器

        rclcpp::Publisher<vision_interface::msg::MatchInfo>::SharedPtr match_pub_;
        rclcpp::Subscription<vision_interface::msg::RadarToSentry>::SharedPtr map_sub_;
        rclcpp::Subscription<vision_interface::msg::RadarCmd>::SharedPtr cmd_sub_;
        rclcpp::TimerBase::SharedPtr rx_timer_;
        rclcpp::TimerBase::SharedPtr tx_timer_;
    };
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<srm_radar::RefereeNode>());
    rclcpp::shutdown();
    return 0;
}
