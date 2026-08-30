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

#include "Common.hpp"
#include "Parser.hpp"
#include "can/usb_can.h"
#include "Utils.hpp"
#include "TripleBuffer.hpp"

class DdsModule
{
public:
    enum class Mode
    {
        NORMAL,  // 正常模式
        PROTECT, // 保护模式
    };

    explicit DdsModule(const ControlCfg &config)
        : dof_nums_(config.dof_nums),
          joint_mapping_(config.joint_mapping),
          current_mode_(Mode::NORMAL),
          config_(config)
    {

        node_ = std::make_shared<rclcpp::Node>("actuator_dds");

        cmd_protect_.reserve(dof_nums_);
        cmd_buffer_.reserve(dof_nums_);
        state_buffer_.reserve(dof_nums_);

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
            config_.command_topic, 10,
            [this](const actuator_msgs::msg::JointsCmd::SharedPtr msg)
            {
                for (const auto &val : joint_mapping_)
                {
                    temp_cmd_.position = msg->data[i].position;
                    temp_cmd_.velocity = msg->data[i].velocity;
                    temp_cmd_.torque = msg->data[i].torque;
                    temp_cmd_.kp = msg->data[i].kp;
                    temp_cmd_.kd = msg->data[i].kd;

                    cmd_buffer_[index].write(temp_cmd_);
                }

                cmd_received_.store(true);
                last_cmd_time_ = std::chrono::steady_clock::now();
            });

        state_pub_ = node_->create_publisher<actuator_msgs::msg::JointsData>(
            config_.state_topic, 10);

        auto period = std::chrono::milliseconds(1000 / config_.control_frequency);
        timer_ = node_->create_wall_timer(period, [this]()
                                          { publish_state(); });
        timer_->cancel();
    }

    ~DdsModule() = default;

    rclcpp::Node::SharedPtr get_node()
    {
        return node_;
    }

    void start_publish()
    {
        timer_->reset();
    }

    void stop_publish()
    {
        timer_->cancel();
    }

    void publish_once()
    {
        publish_state();
    }

    bool has_cmd_received()
    {
        return cmd_received_.exchange(false);
    }

    bool is_cmd_timeout(int timeout_ms = 1000)
    {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_cmd_time_).count();
        return elapsed > timeout_ms;
    }

    std::vector<ActuatorCmd> get_cmds()
    {
        if (current_mode_.load() == Mode::NORMAL)
        {
            std::vector<ActuatorCmd> cmds(dof_nums_);
            for (int i = 0; i < dof_nums_; i++)
            {
                cmds[i] = cmd_buffer_[i].readLatest();
            }
            return cmds;
        }
        return cmd_protect_;
    }

    void update_states(const std::vector<ActuatorState> &states)
    {
        ActuatorState snapshot = states;

        for (auto val : joint_mapping_)
        {
            temp_state_.position = snapshot[val].position;
            temp_state_.velocity = snapshot[val].velocity;
            temp_state_.temperature = snapshot[val].temperature;

            state_buffer_[index].write(temp_state_);
        }

        // check_state_safety();
    }

    Mode get_mode() const
    {
        return current_mode_.load();
    }

    std::string get_protect_reason() const
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return protect_reason_;
    }

    void reset_mode()
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_mode_.store(Mode::NORMAL);
        protect_reason_.clear();
    }

private:
    void publish_state()
    {
        auto msg = actuator_msgs::msg::JointsData();
        msg.stamp = node_->now();
        {
            for (size_t i = 0; i < joint_mapping_.size(); i++)
            {
                int idx = joint_mapping_[i];

                actuator_msgs::msg::JointDataValue data;
                data.position = state_buffer_[idx].readLatest().position;
                data.velocity = state_buffer_[idx].readLatest().velocity;
                data.electric = state_buffer_[idx].readLatest().electric;
                data.temperature = state_buffer_[idx].readLatest().temperature;
                msg.data.push_back(data);
            }
        }

        state_pub_->publish(msg);
    }

    bool check_state_safety()
    {
        for (size_t i = 0; i < state_buffer_.size(); i++)
        {
            // 检查位置超限
            if (state_buffer_[i].readLatest().position < config_.actuator_cfg[joint_mapping_[i]].pos_limit[0] ||
                state_buffer_[i].readLatest().position > config_.actuator_cfg[joint_mapping_[i]].pos_limit[1])
            {
                set_protect("Position out of limit on joint " + std::to_string(i));
                return false;
            }

            // 检查速度超限
            if (std::abs(state_buffer_[i].readLatest().velocity) > config_.actuator_cfg[joint_mapping_[i]].speed_limit)
            {
                set_protect("Velocity over limit on joint " + std::to_string(i));
                return false;
            }

            // 检查温度过高
            if (state_buffer_[i].readLatest().temperature > config_.actuator_cfg[joint_mapping_[i]].temp_limit)
            {
                set_protect("Temperature too high on joint " + std::to_string(i));
                return false;
            }

            // 检查力矩超限
            if (std::abs(state_buffer_[i].readLatest().torque) > config_.actuator_cfg[joint_mapping_[i]].torque_limit)
            {
                set_protect("Torque over limit on joint " + std::to_string(i));
                return false;
            }

        }

        current_mode_.store(Mode::NORMAL);
        protect_reason_.clear();
        return true;
    }

    bool check_command_safety()
    {
        for (size_t i = 0; i < cmd_buffer_.size(); i++)
        {
            if(isnan(cmd_buffer_[i].readLatest().position) || isnan(cmd_buffer_[i].readLatest().velocity) || isnan(cmd_buffer_[i].readLatest().torque))
            {
                set_protect("Command contains NaN on joint " + std::to_string(i));
                return false;
            }

            // 检查位置指令超限
            if (cmd_buffer_[i].readLatest().position < config_.actuator_cfg[joint_mapping_[i]].pos_limit[0] ||
                cmd_buffer_[i].readLatest().position > config_.actuator_cfg[joint_mapping_[i]].pos_limit[1])
            {
                set_protect("Command position out of limit on joint " + std::to_string(i));
                return false;
            }

            // 检查速度指令超限
            if (std::abs(cmd_buffer_[i].readLatest().velocity) > config_.actuator_cfg[joint_mapping_[i]].speed_limit)
            {
                set_protect("Command velocity over limit on joint " + std::to_string(i));
                return false;
            }

            // 检查力矩指令超限
            if (std::abs(cmd_buffer_[i].readLatest().torque) > config_.actuator_cfg[joint_mapping_[i]].torque_limit)
            {
                set_protect("Command torque over limit on joint " + std::to_string(i));
                return false;
            }
        }

        current_mode_.store(Mode::NORMAL);
        protect_reason_.clear();
        return true;
    }

    void set_protect(const std::string &reason)
    {
        current_mode_.store(Mode::PROTECT);
        protect_reason_ = reason;
    }

private:
    ControlCfg config_;

    // ROS2 组件
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<actuator_msgs::msg::JointsCmd>::SharedPtr cmd_sub_;
    rclcpp::Publisher<actuator_msgs::msg::JointsData>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::vector<TripleBuffer<ActuatorCmd>> cmd_protect_;
    std::vector<TripleBuffer<ActuatorCmd>> cmd_buffer_;
    std::vector<TripleBuffer<ActuatorState>> state_buffer_;
    ActuatorCmd temp_cmd_;
    ;
    ActuatorState temp_state_;
    // 配置参数
    int dof_nums_;
    std::vector<int> joint_mapping_;

    // 安全状态
    std::atomic<Mode> current_mode_ = Mode::NORMAL;
    std::string protect_reason_;

    // 指令到达检测
    std::atomic<bool> cmd_received_{false};
    std::chrono::steady_clock::time_point last_cmd_time_;
};
