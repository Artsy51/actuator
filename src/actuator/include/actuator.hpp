#pragma once

#include <iostream>
#include <vector>
#include <algorithm>
#include <mutex>
#include <atomic>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "actuator_msgs/msg/joints_cmd.hpp"
#include "actuator_msgs/msg/joints_data.hpp"

#include "common.hpp"
#include "param_parser.hpp"
#include "can/usb_can.h"
#include "utils.hpp"

/**
 * @brief CAN 总线通信模块
 *        负责与电机驱动器进行 CAN 通信
 */
class CanModule
{
public:
    /**
     * @brief 构造函数
     * @param parser 配置解析器
     */
    explicit CanModule(const ParamParser &parser)
        : config_(parser.get_config())
    {
    }

    ~CanModule() = default;

    /**
     * @brief 初始化 CAN 设备
     */
    void init_can()
    {
        // 收集所有需要使用的 CAN 设备 ID
        for (const auto &id : config_.module_id)
        {
            int module = id[0];
            if (std::find(can_modules_list_.begin(), can_modules_list_.end(), module) == can_modules_list_.end())
            {
                can_modules_list_.push_back(module);
            }
        }

        // 打开每个 CAN 设备
        for (auto module : can_modules_list_)
        {
            std::string dev_path = "/dev/USB2CAN" + std::to_string(module - 1);
            can_device_.set_device(module, openUSBCAN(dev_path.c_str()));

            if (can_device_.get_device(module) == -1)
            {
                std::cout << "USB2_CAN_" << module << " open error" << std::endl;
            }
            else
            {
                std::cout << "USB2_CAN_" << module << " open success" << std::endl;
            }
        }
    }

    /**
     * @brief 获取 CAN 设备列表
     * @return CAN 设备 ID 列表
     */
    const std::vector<int> &get_modules_list() const
    {
        return can_modules_list_;
    }

    /**
     * @brief 发送指令到电机
     * @param cmd 指令数据
     * @param module_id 模块 ID [device, channel, can_id]
     */
    void send_command(const ActuatorCmd &cmd, const std::array<int, 3> &module_id, size_t joint_index)
    {
        if (joint_index >= config_.axis.size() || joint_index >= config_.off_set.size())
        {
            std::cout << "Invalid joint index " << joint_index << " for axis/offset transform" << std::endl;
            return;
        }

        // 构造 CAN 帧
        FrameInfo tx_msg = {
            (uint32_t)module_id[2],
            STANDARD,
            8,
        };

        uint8_t data[8];

        // 先按关节侧安全范围限幅，再转换到电机侧坐标。
        float kp = clamp(cmd.kp, KP_MIN, KP_MAX);
        float kd = clamp(cmd.kd, KD_MIN, KD_MAX);
        float pos = clamp(cmd.position, P_MIN, P_MAX);
        float vel = clamp(cmd.velocity, V_MIN, V_MAX);
        float torque = clamp(cmd.torque, T_MIN, T_MAX);

        // 应用轴向修正
        apply_axis_transform(pos, joint_index, "position", true);
        apply_axis_transform(vel, joint_index, "velocity", true);
        apply_axis_transform(torque, joint_index, "torque", true);

        pos = clamp(pos, P_MIN, P_MAX);
        vel = clamp(vel, V_MIN, V_MAX);
        torque = clamp(torque, T_MIN, T_MAX);

        // 转换为无符号整数
        uint16_t kp_uint = float_to_uint(kp, KP_MIN, KP_MAX, 12);
        uint16_t kd_uint = float_to_uint(kd, KD_MIN, KD_MAX, 9);
        uint16_t pos_uint = float_to_uint(pos, P_MIN, P_MAX, 16);
        uint16_t vel_uint = float_to_uint(vel, V_MIN, V_MAX, 12);
        uint16_t torque_uint = float_to_uint(torque, T_MIN, T_MAX, 12);

        // 打包数据
        data[0] = (0x00 << 5) | ((kp_uint >> 7) & 0x1F);
        data[1] = ((kp_uint & 0x7F) << 1) | ((kd_uint & 0x100) >> 8);
        data[2] = kd_uint & 0xFF;
        data[3] = pos_uint >> 8;
        data[4] = pos_uint & 0xFF;
        data[5] = vel_uint >> 4;
        data[6] = (vel_uint & 0x0F) << 4 | (torque_uint >> 8);
        data[7] = torque_uint & 0xFF;

        // 发送 CAN 帧
        sendUSBCAN(can_device_.get_device(module_id[0]), module_id[1], &tx_msg, data);
        delay_us(140);
    }

    /**
     * @brief 接收单帧电机状态
     * @param states 状态数据列表（输出）
     * @param can_device_id CAN 设备 ID
     * @param module_id_list 模块 ID 列表
     * @param timeout_us 超时时间（微秒）
     * @param updated_index 成功更新的电机索引（可选输出）
     * @return true=成功接收, false=无数据或失败
     */
    bool receive_state(std::vector<ActuatorState> &states, int can_device_id,
                       const std::vector<std::array<int, 3>> &module_id_list,
                       int timeout_us = 1000,
                       size_t *updated_index = nullptr)
    {
        FrameInfo info_rx;
        uint8_t channel;
        uint8_t data_rx[8];

        int ret = readUSBCAN(can_device_.get_device(can_device_id), &channel, &info_rx, data_rx, timeout_us);

        if (ret == -1)
        {
            return false;
        }

        // 只解析问答模式返回报文类型 1
        uint8_t frame_type = data_rx[0] >> 5;
        if (frame_type != 0x01)
        {
            return false;
        }

        // 匹配模块 ID，确认真实关节索引
        std::array<int, 3> received_id = {can_device_id, (int)channel, (int)info_rx.canID};
        size_t joint_index = module_id_list.size();
        for (size_t i = 0; i < module_id_list.size(); i++)
        {
            if (module_id_list[i] == received_id)
            {
                joint_index = i;
                break;
            }
        }

        if (joint_index >= module_id_list.size() ||
            joint_index >= states.size() ||
            joint_index >= config_.axis.size() ||
            joint_index >= config_.off_set.size())
        {
            return false;
        }

        // 解码数据
        uint16_t pos_uint = (data_rx[1] << 8) | data_rx[2];
        uint16_t vel_uint = (data_rx[3] << 4) | ((data_rx[4] & 0xF0) >> 4);
        uint16_t elec_uint = ((data_rx[4] & 0x0F) << 8) | data_rx[5];
        uint16_t temp_uint = data_rx[6] & 0xFF;

        // 转换为物理值
        ActuatorState state;
        state.position = uint_to_float(pos_uint, P_MIN, P_MAX, 16);
        state.velocity = uint_to_float(vel_uint, V_MIN, V_MAX, 12);
        state.electric = uint_to_float(elec_uint, I_MIN, I_MAX, 12);
        state.temperature = (temp_uint - 50) / 2.0f;

        // 应用轴向修正
        apply_axis_transform(state.position, joint_index, "position", false);
        apply_axis_transform(state.velocity, joint_index, "velocity", false);

        states[joint_index] = state;
        if (updated_index != nullptr)
        {
            *updated_index = joint_index;
        }
        return true;
    }

private:
    /**
     * @brief 应用轴向变换（方向修正和偏移）
     * @param data 数据引用
     * @param joint_id 关节索引
     * @param type 数据类型："position", "velocity", "torque"
     * @param forward true=正向变换（发送时），false=反向变换（接收时）
     */
    void apply_axis_transform(float &data, int joint_id, const std::string &type, bool forward)
    {
        if (forward)
        {
            // 发送时: motor = (cmd - offset) / axis
            if (type == "position")
            {
                data = (data - config_.off_set[joint_id]) / config_.axis[joint_id];
            }
            else
            {
                data = data / config_.axis[joint_id];
            }
        }
        else
        {
            // 接收时: joint = motor * axis + offset
            if (type == "position")
            {
                data = data * config_.axis[joint_id] + config_.off_set[joint_id];
            }
            else
            {
                data = data * config_.axis[joint_id];
            }
        }
    }

private:
    CanDevice can_device_;
    ActuatorConfig config_;
    std::vector<int> can_modules_list_;
};

/**
 * @brief DDS 通信模块
 *        负责 ROS2 话题的订阅和发布
 */
class DdsModule
{
public:
    /**
     * @brief 控制模式枚举
     */
    enum class Mode
    {
        NORMAL,   // 正常模式
        PROTECT,  // 保护模式
    };

    /**
     * @brief 构造函数
     * @param config 配置数据
     */
    explicit DdsModule(const ActuatorConfig &config)
        : dof_nums_(config.dof_nums),
          joint_mapping_(config.joint_mapping),
          pos_limit_(config.pos_limit),
          speed_limit_(config.speed_limit),
          torque_limit_(config.torque_limit),
          temp_limit_(config.temp_limit)
    {
        // 创建 ROS2 节点
        node_ = std::make_shared<rclcpp::Node>("actuator_dds");

        // 初始化缓冲区
        cmd_protect_.resize(dof_nums_);
        cmd_buffer_.resize(dof_nums_);
        state_buffer_.resize(dof_nums_);

        // 初始化保护指令（低刚度，保持位置）
        for (int i = 0; i < dof_nums_; i++)
        {
            cmd_protect_[i].position = 0.0f;
            cmd_protect_[i].velocity = 0.0f;
            cmd_protect_[i].torque = 0.0f;
            cmd_protect_[i].kp = 0.0f;
            cmd_protect_[i].kd = 5.0f;
        }

        // 订阅指令话题
        cmd_sub_ = node_->create_subscription<actuator_msgs::msg::JointsCmd>(
            config.command_topic, 10,
            [this](const actuator_msgs::msg::JointsCmd::SharedPtr msg)
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                const size_t update_count = std::min({msg->data.size(), cmd_buffer_.size(), joint_mapping_.size()});
                for (size_t i = 0; i < update_count; i++)
                {
                    int idx = joint_mapping_[i];
                    if (idx < 0 || static_cast<size_t>(idx) >= cmd_buffer_.size())
                    {
                        RCLCPP_ERROR(node_->get_logger(), "Invalid joint_mapping[%zu]=%d for command buffer size %zu",
                                     i, idx, cmd_buffer_.size());
                        continue;
                    }
                    cmd_buffer_[idx].position = msg->data[i].position;
                    cmd_buffer_[idx].velocity = msg->data[i].velocity;
                    cmd_buffer_[idx].torque = msg->data[i].torque;
                    cmd_buffer_[idx].kp = msg->data[i].kp;
                    cmd_buffer_[idx].kd = msg->data[i].kd;
                }
                check_command_safety();
                cmd_received_.store(true);
                last_cmd_time_ = std::chrono::steady_clock::now();
            });

        // 创建状态发布者
        state_pub_ = node_->create_publisher<actuator_msgs::msg::JointsData>(
            config.state_topic, 10);

        // 创建定时器（初始停止）
        auto period = std::chrono::milliseconds(1000 / config.control_frequency);
        timer_ = node_->create_wall_timer(period, [this]()
                                          { publish_state(); });
        timer_->cancel();
    }

    ~DdsModule() = default;

    /**
     * @brief 获取 ROS2 节点
     */
    rclcpp::Node::SharedPtr get_node()
    {
        return node_;
    }

    /**
     * @brief 启动状态发布定时器
     */
    void start_publish()
    {
        timer_->reset();
    }

    /**
     * @brief 停止状态发布定时器
     */
    void stop_publish()
    {
        timer_->cancel();
    }

    /**
     * @brief 手动发布一次状态
     */
    void publish_once()
    {
        publish_state();
    }

    /**
     * @brief 检查是否有新指令到达（检查后自动清除标志）
     * @return true=有新指令
     */
    bool has_cmd_received()
    {
        return cmd_received_.exchange(false);
    }

    /**
     * @brief 检查指令是否超时（超过指定时间未收到新指令）
     * @param timeout_ms 超时时间（毫秒），默认 1000ms
     * @return true=已超时
     */
    bool is_cmd_timeout(int timeout_ms = 1000)
    {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_cmd_time_).count();
        return elapsed > timeout_ms;
    }

    /**
     * @brief 获取指令数据快照
     * @return 指令数据副本
     */
    std::vector<ActuatorCmd> get_cmds()
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (current_mode_ == Mode::NORMAL)
        {
            return cmd_buffer_;
        }
        return cmd_protect_;
    }

    /**
     * @brief 更新状态数据
     * @param states 新的状态数据
     */
    void update_states(const std::vector<ActuatorState> &states)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (states.size() != state_buffer_.size())
        {
            RCLCPP_ERROR(node_->get_logger(), "State size mismatch: got %zu, expected %zu",
                         states.size(), state_buffer_.size());
        }

        const size_t update_count = std::min(states.size(), state_buffer_.size());
        std::copy_n(states.begin(), update_count, state_buffer_.begin());
        check_state_safety();
    }

    /**
     * @brief 获取当前模式
     */
    Mode get_mode() const
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return current_mode_;
    }

    /**
     * @brief 获取保护原因
     */
    std::string get_protect_reason() const
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return protect_reason_;
    }

    /**
     * @brief 重置为正常模式
     */
    void reset_mode()
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_mode_ = Mode::NORMAL;
        protect_reason_.clear();
    }

private:
    /**
     * @brief 发布状态数据
     */
    void publish_state()
    {
        auto msg = actuator_msgs::msg::JointsData();
        msg.stamp = node_->now();

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            const size_t publish_count = std::min(static_cast<size_t>(dof_nums_), joint_mapping_.size());
            for (size_t i = 0; i < publish_count; i++)
            {
                int idx = joint_mapping_[i];
                if (idx < 0 || static_cast<size_t>(idx) >= state_buffer_.size())
                {
                    RCLCPP_ERROR(node_->get_logger(), "Invalid joint_mapping[%zu]=%d for state buffer size %zu",
                                 i, idx, state_buffer_.size());
                    continue;
                }

                actuator_msgs::msg::JointDataValue data;
                data.position = state_buffer_[idx].position;
                data.velocity = state_buffer_[idx].velocity;
                data.electric = state_buffer_[idx].electric;
                data.temperature = state_buffer_[idx].temperature;
                msg.data.push_back(data);
            }
        }

        state_pub_->publish(msg);
    }

    /**
     * @brief 检查状态安全性
     * @return true=安全, false=触发保护
     */
    bool check_state_safety()
    {
        const size_t check_count = std::min({static_cast<size_t>(dof_nums_), state_buffer_.size(), pos_limit_.size()});
        if (check_count != static_cast<size_t>(dof_nums_))
        {
            set_protect("State safety check size mismatch");
            return false;
        }

        for (size_t i = 0; i < check_count; i++)
        {
            // 检查位置超限
            if (state_buffer_[i].position < pos_limit_[i][0] ||
                state_buffer_[i].position > pos_limit_[i][1])
            {
                set_protect("Position out of limit on joint " + std::to_string(i));
                return false;
            }

            // 检查速度超限
            if (std::abs(state_buffer_[i].velocity) > speed_limit_)
            {
                set_protect("Velocity over limit on joint " + std::to_string(i));
                return false;
            }

            // 检查电流超限
            if (state_buffer_[i].electric < I_MIN || state_buffer_[i].electric > I_MAX)
            {
                set_protect("Electric current out of limit on joint " + std::to_string(i));
                return false;
            }

            // 检查温度过高
            if (state_buffer_[i].temperature > temp_limit_)
            {
                set_protect("Temperature too high on joint " + std::to_string(i));
                return false;
            }
        }

        current_mode_ = Mode::NORMAL;
        protect_reason_.clear();
        return true;
    }

    /**
     * @brief 检查指令安全性
     * @return true=安全, false=触发保护
     */
    bool check_command_safety()
    {
        const size_t check_count = std::min({static_cast<size_t>(dof_nums_), cmd_buffer_.size(), pos_limit_.size()});
        if (check_count != static_cast<size_t>(dof_nums_))
        {
            set_protect("Command safety check size mismatch");
            return false;
        }

        for (size_t i = 0; i < check_count; i++)
        {
            // 检查位置指令超限
            if (cmd_buffer_[i].position < pos_limit_[i][0] ||
                cmd_buffer_[i].position > pos_limit_[i][1])
            {
                set_protect("Command position out of limit on joint " + std::to_string(i));
                return false;
            }

            // 检查速度指令超限
            if (std::abs(cmd_buffer_[i].velocity) > speed_limit_)
            {
                set_protect("Command velocity over limit on joint " + std::to_string(i));
                return false;
            }

            // 检查力矩指令超限
            if (std::abs(cmd_buffer_[i].torque) > torque_limit_)
            {
                set_protect("Command torque over limit on joint " + std::to_string(i));
                return false;
            }
        }

        current_mode_ = Mode::NORMAL;
        protect_reason_.clear();
        return true;
    }

    /**
     * @brief 设置保护模式
     * @param reason 保护原因
     */
    void set_protect(const std::string &reason)
    {
        current_mode_ = Mode::PROTECT;
        protect_reason_ = reason;
    }

private:
    // ROS2 组件
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<actuator_msgs::msg::JointsCmd>::SharedPtr cmd_sub_;
    rclcpp::Publisher<actuator_msgs::msg::JointsData>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // 数据缓冲区
    std::vector<ActuatorCmd> cmd_protect_;
    std::vector<ActuatorCmd> cmd_buffer_;
    std::vector<ActuatorState> state_buffer_;
    mutable std::mutex data_mutex_;

    // 配置参数
    int dof_nums_;
    std::vector<int> joint_mapping_;
    std::vector<std::array<float, 2>> pos_limit_;
    float speed_limit_;
    float torque_limit_;
    float temp_limit_;

    // 安全状态
    Mode current_mode_ = Mode::NORMAL;
    std::string protect_reason_;

    // 指令到达检测
    std::atomic<bool> cmd_received_{false};
    std::chrono::steady_clock::time_point last_cmd_time_;
};
