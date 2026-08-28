#pragma once

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <array>

#include "common.hpp"
#include "json/json.hpp"

/**
 * @brief 配置文件解析器
 *        负责从 JSON 文件加载执行器配置
 */
class ParamParser
{
public:
    /**
     * @brief 构造函数
     * @param config_path 配置文件路径
     */
    explicit ParamParser(const std::string &config_path)
        : config_path_(config_path)
    {
        std::cout << "Loading config from: " << config_path_ << std::endl;
    }

    ~ParamParser() = default;

    /**
     * @brief 加载配置文件
     * @return true=成功, false=失败
     */
    bool load_config()
    {
        std::ifstream ifs(config_path_);
        if (!ifs.is_open())
        {
            std::cerr << "Failed to open config file: " << config_path_ << std::endl;
            return false;
        }

        nlohmann::json j;
        try
        {
            ifs >> j;
        }
        catch (const nlohmann::json::parse_error &e)
        {
            std::cerr << "JSON parse error: " << e.what() << std::endl;
            return false;
        }

        try
        {
            parse_json(j);
        }
        catch (const std::exception &e)
        {
            std::cerr << "Config error: " << e.what() << std::endl;
            return false;
        }

        return true;
    }

    /**
     * @brief 获取配置数据
     * @return 配置数据引用
     */
    const ActuatorConfig &get_config() const
    {
        return config_;
    }

private:
    /**
     * @brief 解析 JSON 数据
     * @param j JSON 对象
     */
    void parse_json(const nlohmann::json &j)
    {
        // 标量字段
        config_.control_frequency = j["control_frequency"].get<int>();
        config_.dof_nums = j["dof_nums"].get<int>();
        config_.torque_limit = j["torque_limit"].get<float>();
        config_.speed_limit = j["speed_limit"].get<float>();
        config_.temp_limit = j["temp_limit"].get<float>();

        // 话题字段
        config_.command_topic = j["command_topic"].get<std::string>();
        config_.state_topic = j["state_topic"].get<std::string>();

        // 数组字段
        config_.joint_name = j["joint_name"].get<std::vector<std::string>>();
        config_.axis = j["axis"].get<std::vector<int>>();
        config_.off_set = j["off_set"].get<std::vector<float>>();
        config_.joint_mapping = j["joint_mapping"].get<std::vector<int>>();

        // module_id: 3 元素数组
        config_.module_id.clear();
        for (const auto &arr : j["module_id"])
        {
            std::array<int, 3> id = {arr[0].get<int>(), arr[1].get<int>(), arr[2].get<int>()};
            config_.module_id.push_back(id);
        }

        // pos_limit: 2 元素数组
        config_.pos_limit.clear();
        for (const auto &arr : j["pos_limit"])
        {
            std::array<float, 2> limit = {arr[0].get<float>(), arr[1].get<float>()};
            config_.pos_limit.push_back(limit);
        }

        validate_config();
    }

    void validate_config() const
    {
        if (config_.dof_nums <= 0)
        {
            throw std::runtime_error("dof_nums must be positive");
        }

        const size_t dof = static_cast<size_t>(config_.dof_nums);
        validate_size("joint_name", config_.joint_name.size(), dof);
        validate_size("module_id", config_.module_id.size(), dof);
        validate_size("axis", config_.axis.size(), dof);
        validate_size("off_set", config_.off_set.size(), dof);
        validate_size("pos_limit", config_.pos_limit.size(), dof);
        validate_size("joint_mapping", config_.joint_mapping.size(), dof);

        for (size_t i = 0; i < dof; i++)
        {
            if (config_.axis[i] != 1 && config_.axis[i] != -1)
            {
                throw std::runtime_error("axis[" + std::to_string(i) + "] must be 1 or -1");
            }

            if (config_.pos_limit[i][0] > config_.pos_limit[i][1])
            {
                throw std::runtime_error("pos_limit[" + std::to_string(i) + "] min is greater than max");
            }

            for (size_t j = i + 1; j < dof; j++)
            {
                if (config_.module_id[i] == config_.module_id[j])
                {
                    std::ostringstream oss;
                    oss << "duplicate module_id at joint " << i << " and joint " << j;
                    throw std::runtime_error(oss.str());
                }
            }
        }

        std::vector<bool> mapping_seen(dof, false);
        for (size_t i = 0; i < dof; i++)
        {
            const int mapped_index = config_.joint_mapping[i];
            if (mapped_index < 0 || static_cast<size_t>(mapped_index) >= dof)
            {
                throw std::runtime_error("joint_mapping[" + std::to_string(i) + "] out of range");
            }

            if (mapping_seen[mapped_index])
            {
                throw std::runtime_error("duplicate joint_mapping target " + std::to_string(mapped_index));
            }
            mapping_seen[mapped_index] = true;
        }
    }

    void validate_size(const std::string &name, size_t actual, size_t expected) const
    {
        if (actual != expected)
        {
            std::ostringstream oss;
            oss << name << " size " << actual << " does not match dof_nums " << expected;
            throw std::runtime_error(oss.str());
        }
    }

private:
    ActuatorConfig config_;
    std::string config_path_;
};
