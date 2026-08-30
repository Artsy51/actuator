#pragma once

#include <string>
#include <vector>
#include <array>

#include <thread>
#include <chrono>

struct ActuatorParameterLimits
{
    float position_min = -12.5f; // 位置最小值 (rad)
    float position_max = 12.5f;  // 位置最大值 (rad)
    float velocity_min = -18.0f; // 速度最小值 (rad/s)
    float velocity_max = 18.0f;  // 速度最大值 (rad/s)
    float kp_min = 0.0f;         // Kp 最小值
    float kp_max = 500.0f;       // Kp 最大值
    float kd_min = 0.0f;         // Kd 最小值
    float kd_max = 5.0f;         // Kd 最大值
    float torque_min = -90.0f;   // 力矩最小值 (Nm)
    float torque_max = 90.0f;    // 力矩最大值 (Nm)
};

struct ActuatorCfg
{
    std::string joint_name;         // 关节名称
    int module_id;                  // 模块 ID
    int channel_id;                 // 通道 ID
    int motor_id;                   // 电机 ID
    int axis;                       // 轴向方向 (1 或 -1)
    float offset;                   // 位置偏移 (rad)
    std::array<float, 2> pos_limit; // 位置限制 [min, max]
    float torque_limit;             // 力矩限制 (Nm)
    float temp_limit;               // 温度限制 (°C)
    float speed_limit;              // 速度限制 (rad/s)
};

struct ActuatorCmd
{
    float position; // 位置指令 (rad)
    float velocity; // 速度指令 (rad/s)
    float torque;   // 力矩指令 (Nm)
    float kp;       // 位置增益
    float kd;       // 速度增益
};

struct ActuatorState
{
    float position;    // 实际位置 (rad)
    float velocity;    // 实际速度 (rad/s)
    float temperature; // 实际温度 (°C)
};

struct ControlCfg
{
    int control_frequency;     // 控制频率 (Hz)
    int dof_nums;              // 自由度数量
    std::string command_topic; // 指令话题名
    std::string state_topic;   // 状态话题名

    std::vector<ActuatorCfg> actuator_cfg; // 关节配置列表
    std::vector<ActuatorCmd> joints_cmd;        // 关节指令列表
    std::vector<ActuatorState> joints_state;    // 关节状态列表
    std::vector<int> joint_mapping;        // 关节映射
};

enum class Status
{
    OK = 0,
    WARNING = 1,
    ERROR = 2
};

struct CanDevice
{
    int usb2can_1 = -1; // USB2CAN 设备 1
    int usb2can_2 = -1; // USB2CAN 设备 2
    int usb2can_3 = -1; // USB2CAN 设备 3
    int usb2can_4 = -1; // USB2CAN 设备 4

    int get_device(int module_id) const
    {
        switch (module_id)
        {
        case 1:
            return usb2can_1;
        case 2:
            return usb2can_2;
        case 3:
            return usb2can_3;
        case 4:
            return usb2can_4;
        default:
            return -1;
        }
    }

    void set_device(int module_id, int fd)
    {
        switch (module_id)
        {
        case 1:
            usb2can_1 = fd;
            break;
        case 2:
            usb2can_2 = fd;
            break;
        case 3:
            usb2can_3 = fd;
            break;
        case 4:
            usb2can_4 = fd;
            break;
        default:
            break;
        }
    }
};
