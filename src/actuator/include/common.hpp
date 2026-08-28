#pragma once

#include <string>
#include <vector>
#include <array>

#include <thread>
#include <chrono>

// 位置范围 (rad)
#define P_MIN -12.5f
#define P_MAX 12.5f

// 速度范围 (rad/s)
#define V_MIN -18.0f
#define V_MAX 18.0f

// Kp 范围
#define KP_MIN 0.0f
#define KP_MAX 500.0f

// Kd 范围
#define KD_MIN 0.0f
#define KD_MAX 5.0f

// 力矩范围 (Nm)
#define T_MIN -90.0f
#define T_MAX 90.0f

// 问答模式返回报文类型 1 的实际电流范围 (A)
#define I_MIN -30.0f
#define I_MAX 30.0f

/**
 * @brief 执行器配置结构体
 */
struct ActuatorConfig
{
    int control_frequency;                    // 控制频率 (Hz)
    int dof_nums;                             // 自由度数量
    float torque_limit;                       // 力矩限制 (Nm)
    float speed_limit;                        // 速度限制 (rad/s)
    float temp_limit;                         // 温度限制 (°C)

    std::string command_topic;                // 指令话题名
    std::string state_topic;                  // 状态话题名

    std::vector<std::string> joint_name;      // 关节名称列表
    std::vector<std::array<int, 3>> module_id; // 模块 ID 列表 [device, channel, can_id]
    std::vector<int> axis;                    // 轴向方向 (1 或 -1)
    std::vector<float> off_set;               // 位置偏移 (rad)
    std::vector<std::array<float, 2>> pos_limit; // 位置限制 [min, max]
    std::vector<int> joint_mapping;           // 关节映射
};

/**
 * @brief 执行器指令结构体
 */
struct ActuatorCmd
{
    float position;   // 位置指令 (rad)
    float velocity;   // 速度指令 (rad/s)
    float torque;     // 力矩指令 (Nm)
    float kp;         // 位置增益
    float kd;         // 速度增益
};

/**
 * @brief 执行器状态结构体
 */
struct ActuatorState
{
    float position;     // 实际位置 (rad)
    float velocity;     // 实际速度 (rad/s)
    float electric;     // 实际电流 (A)
    float temperature;  // 实际温度 (°C)
};

/**
 * @brief CAN 设备管理结构体
 */
struct CanDevice
{
    int usb2can_1 = -1;  // USB2CAN 设备 1
    int usb2can_2 = -1;  // USB2CAN 设备 2
    int usb2can_3 = -1;  // USB2CAN 设备 3
    int usb2can_4 = -1;  // USB2CAN 设备 4

    /**
     * @brief 获取 CAN 设备文件描述符
     * @param module_id 模块 ID (1-4)
     * @return 文件描述符，失败返回 -1
     */
    int get_device(int module_id) const
    {
        switch (module_id)
        {
            case 1: return usb2can_1;
            case 2: return usb2can_2;
            case 3: return usb2can_3;
            case 4: return usb2can_4;
            default: return -1;
        }
    }

    /**
     * @brief 设置 CAN 设备文件描述符
     * @param module_id 模块 ID (1-4)
     * @param fd 文件描述符
     */
    void set_device(int module_id, int fd)
    {
        switch (module_id)
        {
            case 1: usb2can_1 = fd; break;
            case 2: usb2can_2 = fd; break;
            case 3: usb2can_3 = fd; break;
            case 4: usb2can_4 = fd; break;
            default: break;
        }
    }
};
