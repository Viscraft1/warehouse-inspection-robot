#pragma once

#include <string>

#include "rclcpp/rclcpp.hpp"

namespace origincar_nav_standalone {

// 语义等价于 nav2_util::declare_parameter_if_not_declared
template <typename T>
void declareParameterIfNotDeclared(
    rclcpp::Node::SharedPtr node, const std::string & name, const T & default_value) {
    if (!node->has_parameter(name)) {
        node->declare_parameter<T>(name, default_value);
    }
}

// 同上,接受裸指针
template <typename T>
void declareParameterIfNotDeclared(
    rclcpp::Node * node, const std::string & name, const T & default_value) {
    if (!node->has_parameter(name)) {
        node->declare_parameter<T>(name, default_value);
    }
}

inline void declareParameterIfNotDeclared(
    rclcpp::Node::SharedPtr node, const std::string & name,
    const rclcpp::ParameterValue & default_value) {
    if (!node->has_parameter(name)) {
        node->declare_parameter(name, default_value);
    }
}

inline void declareParameterIfNotDeclared(
    rclcpp::Node * node, const std::string & name,
    const rclcpp::ParameterValue & default_value) {
    if (!node->has_parameter(name)) {
        node->declare_parameter(name, default_value);
    }
}

}  // namespace origincar_nav_standalone
