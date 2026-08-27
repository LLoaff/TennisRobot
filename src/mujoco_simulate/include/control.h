#ifndef CONTROL_H
#define CONTROL_H

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <mujoco/mujoco.h>
#include <thread>

#define Radius 0.0475 // 轮子半径
#define WIDTH 0.11 // 小车宽

class ControlNode:public rclcpp::Node{
public:
    ControlNode(mjModel* model,mjData* data,const char* topic_name);
    ~ControlNode();
private:
    void CmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    mjModel* _mjmodel;
    mjData* _mjdata;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
};

#endif