#ifndef LOWCMD_H
#define LOWCMD_H

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "math_tool.h"

class lowcmd: public rclcpp::Node{
public:
    lowcmd();

    void Update(float vx,float vw);
private:
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _cmd_pub;
};




#endif

