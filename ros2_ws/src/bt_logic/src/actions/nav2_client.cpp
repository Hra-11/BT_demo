#include "bt_logic/actions/nav2_client.hpp"
#include <iostream>

Nav2Client::Nav2Client(const std::string& name, const BT::NodeConfig& config)
    : BT::SyncActionNode(name, config) {}

// 定义接口：我们需要一个叫 "target_zone" 的输入参数
BT::PortsList Nav2Client::providedPorts() {
    return { BT::InputPort<std::string>("target_zone") };
}

BT::NodeStatus Nav2Client::tick() {
    std::string zone;
        // 从黑板读取数据，如果没读到就报错返回失败
    if (!getInput("target_zone", zone)) {
        std::cout << "[Nav2导航节点] 🚨 错误：未提供目标区域！" << std::endl;
        return BT::NodeStatus::FAILURE;
    }
    
    std::cout << "🚀 [Nav2导航节点] 接收到任务，正在调用底层算法前往区域: [" << zone << "] ..." << std::endl;
    
    // 预留处：将来在这里替换为真正的 ROS2 Action Client 发送目标点给 Nav2
    
    std::cout << "✅ [Nav2导航节点] 到达目标区域！" << std::endl;
    return BT::NodeStatus::SUCCESS;
}
