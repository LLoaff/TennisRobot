#include "Low/lowcmd.h"

lowcmd::lowcmd():Node("lowcmd_node"){
    _cmd_pub = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel",10);
}

void lowcmd::Update(float vx,float vw){
    geometry_msgs::msg::Twist cmd_msg;
    cmd_msg.linear.x = vx;
    cmd_msg.angular.z = vw;

    _cmd_pub->publish(cmd_msg);
}

