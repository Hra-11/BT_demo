#pragma once
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

// 定义一个前往指定区域的导航节点
class Nav2Client : public BT::SyncActionNode {
public:
    // 构造函数
    Nav2Client(const std::string& name, const BT::NodeConfig& config);
    
    // 【核心接口预留】声明该节点需要从黑板获取什么数据
    static BT::PortsList providedPorts();
    
    // 执行逻辑
    BT::NodeStatus tick() override;
};
