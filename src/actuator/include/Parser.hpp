#pragma once

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <array>
#include <set>

#include <yaml-cpp/yaml.h>

#include "common.hpp"

class ParamParser
{
public:
    explicit ParamParser(const std::string &config_path)
        : config_path_(config_path)
    {
        std::cout << "Loading config from: " << config_path_ << std::endl;
    }

    ~ParamParser() = default;

    bool load_config()
    {
        try
        {
            const YAML::Node root = YAML::LoadFile(config_path_);
            parse_yaml(root);
        }
        catch (const YAML::Exception &e)
        {
            std::cerr << "YAML parse error: " << e.what() << std::endl;
            return false;
        }
        catch (const std::exception &e)
        {
            std::cerr << "Config error: " << e.what() << std::endl;
            return false;
        }

        return true;
    }

    const ControlCfg &get_config() const
    {
        return config_;
    }

private:
    void parse_yaml(const YAML::Node &root)
    {
        config_.control_frequency = root["control_frequency"].as<int>();
        config_.command_topic = root["command_topic"].as<std::string>();
        config_.state_topic = root["state_topic"].as<std::string>();

        const YAML::Node &joints = root["joints"];
        if (!joints || !joints.IsMap())
        {
            throw std::runtime_error("joints must be a map");
        }

        config_.actuator_cfg.clear();
        config_.actuator_cfg.reserve(joints.size());

        for (const auto &joint : joints)
        {
            const std::string joint_name = joint.first.as<std::string>();
            const YAML::Node &node = joint.second;

            ActuatorCfg cfg;
            cfg.joint_name = joint_name;
            cfg.module_id = node["module_id"].as<int>();
            cfg.channel_id = node["channel_id"].as<int>();
            cfg.motor_id = node["motor_id"].as<int>();
            cfg.axis = node["axis"].as<int>();
            cfg.offset = node["offset"].as<float>();

            const YAML::Node &pos_limit = node["pos_limit"];
            cfg.pos_limit[0] = pos_limit["min"].as<float>();
            cfg.pos_limit[1] = pos_limit["max"].as<float>();

            cfg.torque_limit = node["torque_limit"].as<float>();
            cfg.temp_limit = node["temp_limit"].as<float>();
            cfg.speed_limit = node["speed_limit"].as<float>();

            config_.actuator_cfg.push_back(cfg);
        }

        config_.dof_nums = static_cast<int>(config_.actuator_cfg.size());

        if (root["joint_mapping"])
        {
            config_.joint_mapping = root["joint_mapping"].as<std::vector<int>>();
        }
        else
        {
            config_.joint_mapping.resize(config_.actuator_cfg.size());
            for (size_t i = 0; i < config_.actuator_cfg.size(); ++i)
            {
                config_.joint_mapping[i] = static_cast<int>(i);
            }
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
        validate_size("actuator_cfg", config_.actuator_cfg.size(), dof);
        validate_size("joint_mapping", config_.joint_mapping.size(), dof);

        std::set<std::string> motor_keys;
        for (size_t i = 0; i < dof; ++i)
        {
            const ActuatorCfg &cfg = config_.actuator_cfg[i];

            if (cfg.axis != 1 && cfg.axis != -1)
            {
                throw std::runtime_error("axis[" + std::to_string(i) + "] must be 1 or -1");
            }

            if (cfg.pos_limit[0] > cfg.pos_limit[1])
            {
                throw std::runtime_error("pos_limit[" + std::to_string(i) + "] min is greater than max");
            }

            std::ostringstream oss;
            oss << cfg.module_id << ':' << cfg.channel_id << ':' << cfg.motor_id;
            const std::string motor_key = oss.str();
            if (!motor_keys.insert(motor_key).second)
            {
                throw std::runtime_error("duplicate motor address at joint " + cfg.joint_name);
            }
        }

        std::vector<bool> mapping_seen(dof, false);
        for (size_t i = 0; i < dof; ++i)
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
    ControlCfg config_;
    std::string config_path_;
};
