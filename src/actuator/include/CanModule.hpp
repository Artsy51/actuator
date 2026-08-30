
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

class CanModule
{
public:
    explicit CanModule(const ControlCfg &config)
        : config_(config)
    {
    }

    ~CanModule() = default;

    void init_can()
    {
        for (const auto &actuator_cfg : config_.actuator_cfg)
        {
            int module = actuator_cfg.module_id;
            if (std::find(can_modules_list_.begin(), can_modules_list_.end(), module) == can_modules_list_.end())
            {
                can_modules_list_.push_back(module);
            }
        }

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

    const std::vector<int> &get_modules_list() const
    {
        return can_modules_list_;
    }

    void send_command(const ActuatorCmd &cmd, int module_id, int channel, int can_id, size_t joint_index,int delay_us = 140)
    {

        // 构造 CAN 帧
        FrameInfo tx_msg = {
            (uint32_t)can_id,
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
        apply_axis_transform(pos, config_.actuator_cfg[joint_index], "position", true);
        apply_axis_transform(vel, config_.actuator_cfg[joint_index], "velocity", true);
        apply_axis_transform(torque, config_.actuator_cfg[joint_index], "torque", true);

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
        sendUSBCAN(can_device_.get_device(module_id), channel, &tx_msg, data);
        delay_us(delay_us);
    }

    bool receive_state(std::vector<ActuatorState> &states, int can_device_id,
                       int module_id,int channel, int can_id,
                       int timeout_us = 1000,
                       size_t *updated_index = nullptr)
    {
        FrameInfo info_rx;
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
            joint_index >= config_.actuator_cfg.size())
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
        apply_axis_transform(state.position, config_.actuator_cfg[joint_index], "position", false);
        apply_axis_transform(state.velocity, config_.actuator_cfg[joint_index], "velocity", false);

        states[joint_index] = state;
        if (updated_index != nullptr)
        {
            *updated_index = joint_index;
        }
        return true;
    }

private:
    void apply_axis_transform(float &data, ActuatorCfg actuator_cfg, const std::string &type, bool forward)
    {
        if (forward)
        {
            // 发送时: motor = (cmd - offset) / axis
            if (type == "position")
            {
                data = (data - actuator_cfg.offset) / actuator_cfg.axis;
            }
            else
            {
                data = data / actuator_cfg.axis;
            }
        }
        else
        {
            // 接收时: joint = motor * axis + offset
            if (type == "position")
            {
                data = data * actuator_cfg.axis + actuator_cfg.offset;
            }
            else
            {
                data = data * actuator_cfg.axis;
            }
        }
    }

private:
    CanDevice can_device_;
    ControlCfg config_;
    std::vector<int> can_modules_list_;
};
