/**
 * @file test.cpp
 * @brief 测试/监视节点
 *        test   模式：发送零指令，定时打印状态信息
 *        monitor 模式：仅订阅状态话题并打印，不发送指令
 *
 *        用法: ros2 run actuator test <test|monitor>
 */

#include <iostream>
#include <chrono>
#include <memory>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "actuator_msgs/msg/joints_cmd.hpp"
#include "actuator_msgs/msg/joints_data.hpp"

#include "common.hpp"
#include "param_parser.hpp"

/**
 * @brief 运行模式
 */
enum class RunMode
{
    TEST,     // 测试模式：发送零指令 + 打印状态
    MONITOR   // 监视模式：仅打印状态
};

/**
 * @brief 测试/监视节点类
 */
class TestNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     * @param config 配置数据
     * @param mode   运行模式
     */
    explicit TestNode(const ActuatorConfig &config, RunMode mode)
        : Node(mode == RunMode::TEST ? "test_node" : "monitor_node"),
          mode_(mode),
          dof_nums_(config.dof_nums),
          control_frequency_(config.control_frequency),
          joint_names_(config.joint_name)
    {
        state_buffer_.resize(dof_nums_);

        // 创建状态订阅者（两种模式都需要）
        state_sub_ = this->create_subscription<actuator_msgs::msg::JointsData>(
            config.state_topic, 10,
            [this](const actuator_msgs::msg::JointsData::SharedPtr msg)
            {
                on_state_received(msg);
            });

        // 创建定时器，每 2 秒打印一次状态（两种模式都需要）
        auto print_period = std::chrono::seconds(2);
        print_timer_ = this->create_wall_timer(print_period, [this]()
                                                { print_state(); });

        // 测试模式：额外创建指令发布者和发送定时器
        if (mode_ == RunMode::TEST)
        {
            cmd_pub_ = this->create_publisher<actuator_msgs::msg::JointsCmd>(
                config.command_topic, 10);

            auto cmd_period = std::chrono::milliseconds(1000 / control_frequency_);
            cmd_timer_ = this->create_wall_timer(cmd_period, [this]()
                                                  { publish_zero_cmd(); });

            RCLCPP_INFO(this->get_logger(), "Test node started, DOF: %d, Freq: %d Hz",
                         dof_nums_, control_frequency_);
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Monitor node started, DOF: %d",
                         dof_nums_);
        }
    }

private:
    /**
     * @brief 发送零指令
     */
    void publish_zero_cmd()
    {
        auto msg = actuator_msgs::msg::JointsCmd();
        msg.stamp = this->now();

        for (int i = 0; i < dof_nums_; i++)
        {
            actuator_msgs::msg::JointCmdValue cmd;
            cmd.position = 0.0f;
            cmd.velocity = 0.0f;
            cmd.torque = 0.0f;
            cmd.kp = 0.0f;
            cmd.kd = 0.0f;
            msg.data.push_back(cmd);
        }

        cmd_pub_->publish(msg);
    }

    /**
     * @brief 状态接收回调
     * @param msg 状态消息
     */
    void on_state_received(const actuator_msgs::msg::JointsData::SharedPtr msg)
    {
        for (size_t i = 0; i < msg->data.size() && i < state_buffer_.size(); i++)
        {
            state_buffer_[i].position = msg->data[i].position;
            state_buffer_[i].velocity = msg->data[i].velocity;
            state_buffer_[i].electric = msg->data[i].electric;
            state_buffer_[i].temperature = msg->data[i].temperature;
        }
    }

    /**
     * @brief 打印状态信息
     */
    void print_state()
    {
        std::stringstream ss;
        ss << "\n===== State Data =====\n";

        // 按腿分组打印，每组 3 个关节
        const char *leg_names[] = {"FR", "FL", "RR", "RL"};
        for (int leg = 0; leg < 4; leg++)
        {
            int base = leg * 3;
            ss << leg_names[leg] << ": ";
            for (int j = 0; j < 3; j++)
            {
                int idx = base + j;
                ss << std::left << std::setw(8) << joint_names_[idx];
                ss << std::right << std::setw(8) << std::fixed << std::setprecision(3) << state_buffer_[idx].position;
                ss << std::setw(8) << std::fixed << std::setprecision(3) << state_buffer_[idx].velocity;
                ss << "  ";
            }
            ss << "\n";
        }

        // //只打印 RR 腿（索引 6,7,8）
        // ss << "RR: ";
        // for (int j = 0; j < 3; j++)
        // {
        //     int idx = 6 + j;
        //     ss << joint_names_[idx] << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].position << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].velocity << "  ";
        // }
        // ss << "\n";
        // ss << "======================\n";

        // //只打印 RL 腿（索引 9,10,11）
        // ss << "RL: ";
        // for (int j = 0; j < 3; j++)
        // {
        //     int idx = 9 + j;
        //     ss << joint_names_[idx] << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].position << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].velocity << "  ";
        // }
        // ss << "\n";

        // // 只打印 FR 腿（索引 0,1,2）
        // ss << "FR: ";
        // for (int j = 0; j < 3; j++)
        // {
        //     int idx = 0 + j;
        //     ss << joint_names_[idx] << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].position << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].velocity << "  ";
        // }
        // ss << "\n";

        // // 只打印 FL 腿（索引 3,4,5）
        // ss << "FL: ";
        // for (int j = 0; j < 3; j++)
        // {
        //     int idx = 3 + j;
        //     ss << joint_names_[idx] << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].position << " ";
        //     ss << std::fixed << std::setprecision(3) << state_buffer_[idx].velocity << "  ";
        // }
        // ss << "\n";
        

        RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
    }

private:
    rclcpp::Publisher<actuator_msgs::msg::JointsCmd>::SharedPtr cmd_pub_;
    rclcpp::Subscription<actuator_msgs::msg::JointsData>::SharedPtr state_sub_;
    rclcpp::TimerBase::SharedPtr cmd_timer_;
    rclcpp::TimerBase::SharedPtr print_timer_;

    RunMode mode_;
    int dof_nums_;
    int control_frequency_;
    std::vector<ActuatorState> state_buffer_;
    std::vector<std::string> joint_names_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 解析运行模式：ros2 run actuator test <test|monitor>
    if (argc < 2)
    {
        std::cerr << "Usage: ros2 run actuator test <test|monitor>" << std::endl;
        std::cerr << "  test    - 发送零指令，定时打印状态信息" << std::endl;
        std::cerr << "  monitor - 仅订阅状态话题并打印，不发送指令" << std::endl;
        return -1;
    }

    RunMode mode;
    std::string arg(argv[1]);
    if (arg == "test")
    {
        mode = RunMode::TEST;
    }
    else if (arg == "monitor")
    {
        mode = RunMode::MONITOR;
    }
    else
    {
        std::cerr << "Unknown mode: " << arg << std::endl;
        std::cerr << "Usage: ros2 run actuator test <test|monitor>" << std::endl;
        std::cerr << "  test    - 发送零指令，定时打印状态信息" << std::endl;
        std::cerr << "  monitor - 仅订阅状态话题并打印，不发送指令" << std::endl;
        return -1;
    }

    // 加载配置
    std::string pkg_path = ament_index_cpp::get_package_share_directory("actuator");
    std::string config_path = pkg_path + "/config.json";
    ParamParser parser(config_path);
    if (!parser.load_config())
    {
        std::cerr << "Failed to load config" << std::endl;
        return -1;
    }
    const ActuatorConfig &config = parser.get_config();

    // 创建节点
    auto node = std::make_shared<TestNode>(config, mode);

    RCLCPP_INFO(node->get_logger(), "Spinning...");

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
