/**
 * @file actuator_node.cpp
 * @brief 电机执行器主控制节点
 *        负责 ROS2 与 CAN 总线之间的双向通信
 */

#include <iostream>
#include <vector>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <algorithm>
#include <sstream>
#include <iomanip>

#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

#include "common.hpp"
#include "param_parser.hpp"
#include "actuator.hpp"

#define data_frequency_output

#ifdef data_frequency_output
#ifndef data_frequency_output_interval_ms
#define data_frequency_output_interval_ms 1000
#endif
#endif

/**
 * @brief 电机执行器节点类
 */
class ActuatorNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     * @param config 配置数据
     */
    explicit ActuatorNode(const ActuatorConfig &config)
        : Node("actuator_node"),
          dof_nums_(config.dof_nums),
          config_(config),
          running_(true)
    {
        // 初始化状态缓冲区
        states_.resize(dof_nums_);

#ifdef data_frequency_output
        data_update_counts_.resize(dof_nums_);
        data_frequency_last_output_ = std::chrono::steady_clock::now();
#endif

        // 创建 DDS 模块
        dds_ = std::make_unique<DdsModule>(config);

        RCLCPP_INFO(this->get_logger(), "Actuator node created, DOF: %d", dof_nums_);
    }

    /**
     * @brief 析构函数，停止所有线程
     */
    ~ActuatorNode()
    {
        stop_receive_threads();
    }

    /**
     * @brief 初始化 CAN 设备
     * @param parser 配置解析器
     */
    void init_can(const ParamParser &parser)
    {
        can_ = std::make_unique<CanModule>(parser);
        can_->init_can();

        RCLCPP_INFO(this->get_logger(), "CAN modules initialized");
    }

    /**
     * @brief 启动接收线程
     */
    void start_receive_threads()
    {
        running_ = true;
        for (auto &module_id : can_->get_modules_list())
        {
            // 为每个模块创建独立的接收线程
            receive_threads_.emplace_back(&ActuatorNode::receive_thread_func, this, module_id);
            RCLCPP_INFO(this->get_logger(), "Started receive thread for module %d", module_id);
        }
        receive_threads_running_ = true;
    }

    /**
     * @brief 停止接收线程
     */
    void stop_receive_threads()
    {
        if (!receive_threads_running_)
        {
            return;
        }
        running_ = false;
        for (auto &thread : receive_threads_)
        {
            if (thread.joinable())
            {
                thread.join();
            }
        }
        receive_threads_.clear();
        receive_threads_running_ = false;
        RCLCPP_INFO(this->get_logger(), "All receive threads stopped");
    }

    /**
     * @brief 检查接收线程是否在运行
     */
    bool are_receive_threads_running() const
    {
        return receive_threads_running_;
    }

    /**
     * @brief 检查是否有新指令到达（检查后自动清除标志）
     */
    bool has_cmd_received()
    {
        return dds_->has_cmd_received();
    }

    /**
     * @brief 检查指令是否超时
     */
    bool is_cmd_timeout()
    {
        return dds_->is_cmd_timeout();
    }

    /**
     * @brief 获取 DDS 模块的 ROS2 节点
     * @return ROS2 节点指针
     */
    rclcpp::Node::SharedPtr get_ros_node()
    {
        return dds_->get_node();
    }

    /**
     * @brief 运行一次控制循环（仅发送指令）
     */
    void spin_once()
    {
        // 1. 从 ROS2 获取指令（已应用 joint_mapping）
        auto cmds = dds_->get_cmds();

        // 2. 发送指令到各电机
        const size_t command_count = std::min({static_cast<size_t>(dof_nums_), cmds.size(), config_.module_id.size()});
        if (command_count != static_cast<size_t>(dof_nums_))
        {
            RCLCPP_ERROR(this->get_logger(), "Command size mismatch: dof=%d, cmds=%zu, module_id=%zu",
                         dof_nums_, cmds.size(), config_.module_id.size());
        }

        for (size_t i = 0; i < command_count; i++)
        {
            can_->send_command(cmds[i], config_.module_id[i], i);
        }

        // 3. 获取状态并更新到 DDS（线程安全）
        std::vector<ActuatorState> states_snapshot;
        {
            std::lock_guard<std::mutex> lock(states_mutex_);
            states_snapshot = states_;
        }
        dds_->update_states(states_snapshot);

        // 发布一次状态
        dds_->publish_once();

#ifdef data_frequency_output
        output_data_frequency_if_needed();
#endif
    }

    /**
     * @brief 启动状态发布
     */
    void start_publish()
    {
        dds_->start_publish();
    }

    /**
     * @brief 停止状态发布
     */
    void stop_publish()
    {
        dds_->stop_publish();
    }

private:
    /**
     * @brief 接收线程函数
     * @param module_id 模块 ID
     */
    void receive_thread_func(int module_id)
    {
        RCLCPP_INFO(this->get_logger(), "Receive thread started for module %d", module_id);

        while (running_ && rclcpp::ok())
        {
            // 持续读取该模块的 CAN 数据
            // receive_state 内部会匹配 module_id 并更新 states_
#ifdef data_frequency_output
            size_t updated_index = 0;
            bool state_updated = false;
            {
                std::lock_guard<std::mutex> lock(states_mutex_);
                state_updated = can_->receive_state(states_, module_id, config_.module_id, 1000, &updated_index);
            }

            if (state_updated)
            {
                record_data_update(updated_index);
            }
#else
            {
                std::lock_guard<std::mutex> lock(states_mutex_);
                can_->receive_state(states_, module_id, config_.module_id);
            }
#endif

            // 短暂休眠，避免占用过多 CPU
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }

        RCLCPP_INFO(this->get_logger(), "Receive thread stopped for module %d", module_id);
    }

#ifdef data_frequency_output
    /**
     * @brief 记录单个电机状态成功更新次数
     * @param joint_index 电机索引
     */
    void record_data_update(size_t joint_index)
    {
        std::lock_guard<std::mutex> lock(data_frequency_mutex_);
        if (joint_index >= data_update_counts_.size())
        {
            RCLCPP_ERROR(this->get_logger(), "Invalid updated joint index %zu for frequency counter size %zu",
                         joint_index, data_update_counts_.size());
            return;
        }

        data_update_counts_[joint_index]++;
    }

    /**
     * @brief 按宏配置周期输出每个电机的数据更新频率
     */
    void output_data_frequency_if_needed()
    {
        const auto now = std::chrono::steady_clock::now();
        std::vector<size_t> counts_snapshot;
        double elapsed_seconds = 0.0;

        {
            std::lock_guard<std::mutex> lock(data_frequency_mutex_);
            const auto elapsed = now - data_frequency_last_output_;
            if (elapsed < std::chrono::milliseconds(data_frequency_output_interval_ms))
            {
                return;
            }

            elapsed_seconds = std::chrono::duration<double>(elapsed).count();
            if (elapsed_seconds <= 0.0)
            {
                return;
            }

            counts_snapshot = data_update_counts_;
            std::fill(data_update_counts_.begin(), data_update_counts_.end(), 0);
            data_frequency_last_output_ = now;
        }

        std::ostringstream ss;
        ss << std::fixed << std::setprecision(1);
        ss << "\n===== Motor Update Freq (Hz) =====\n";

        // 按腿分组打印，每组 3 个关节，格式参考 test.cpp
        const char *leg_names[] = {"FR", "FL", "RR", "RL"};
        for (int leg = 0; leg < 4; leg++)
        {
            const size_t base = static_cast<size_t>(leg * 3);
            ss << leg_names[leg] << ": ";
            for (size_t j = 0; j < 3; j++)
            {
                const size_t idx = base + j;
                if (idx >= counts_snapshot.size())
                {
                    break;
                }

                const double frequency = static_cast<double>(counts_snapshot[idx]) / elapsed_seconds;
                const std::string joint_name = (idx < config_.joint_name.size()) ? config_.joint_name[idx] : "unknown";
                ss << joint_name << " " << frequency << "  ";
            }
            ss << "\n";
        }
        ss << "=================================\n";

        RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
    }
#endif

private:
    int dof_nums_;
    ActuatorConfig config_;

    std::unique_ptr<CanModule> can_;
    std::unique_ptr<DdsModule> dds_;
    std::vector<ActuatorState> states_;

    // 线程相关
    std::vector<std::thread> receive_threads_;
    std::mutex states_mutex_;
    std::atomic<bool> running_;
    bool receive_threads_running_ = false;

#ifdef data_frequency_output
    std::vector<size_t> data_update_counts_;
    std::mutex data_frequency_mutex_;
    std::chrono::steady_clock::time_point data_frequency_last_output_;
#endif
};

int main(int argc, char *argv[])
{
    // 初始化 ROS2
    rclcpp::init(argc, argv);

    // 加载配置文件
    std::string pkg_path = ament_index_cpp::get_package_share_directory("actuator");
    std::string config_path = pkg_path + "/config.json";

    ParamParser parser(config_path);
    if (!parser.load_config())
    {
        std::cerr << "Failed to load config file" << std::endl;
        return -1;
    }
    const ActuatorConfig &config = parser.get_config();

    // 创建执行器节点
    auto node = std::make_shared<ActuatorNode>(config);

    // 初始化 CAN 设备
    node->init_can(parser);

    // 不在启动时启动接收线程和发布，等待第一条指令到达
    RCLCPP_INFO(node->get_ros_node()->get_logger(), "Actuator node started, waiting for commands...");

    // 事件驱动主循环
    while (rclcpp::ok())
    {
        // 处理 ROS2 回调（触发指令到达回调）
        rclcpp::spin_some(node->get_ros_node());

        // 检查是否有新指令到达
        if (node->has_cmd_received())
        {
            // 如果接收线程未启动，启动之
            if (!node->are_receive_threads_running())
            {
                node->start_receive_threads();
                RCLCPP_INFO(node->get_ros_node()->get_logger(), "Receive threads started on first command");
            }

            // 执行一次控制循环：发送指令 + 更新状态 + 发布
            node->spin_once();
        }
        else if (node->are_receive_threads_running() && node->is_cmd_timeout())
        {
            // 超过 1 秒没有收到指令，停止接收线程
            node->stop_receive_threads();
            RCLCPP_WARN(node->get_ros_node()->get_logger(), "Command timeout (1s), receive threads stopped");
        }

        // 短暂休眠，避免空转占用 CPU
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // 清理
    node->stop_receive_threads();
    rclcpp::shutdown();

    return 0;
}
