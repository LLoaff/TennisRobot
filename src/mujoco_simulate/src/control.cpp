#include "control.h"


ControlNode::ControlNode(mjModel* model,mjData* data,const char* topic_name):Node("control_node"),
_mjmodel(model), _mjdata(data){

    cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
        topic_name, 10, std::bind(&ControlNode::CmdVelCallback, this, std::placeholders::_1));
        
}


void ControlNode::CmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg){
    // 左轮:
    _mjdata->ctrl[0] = (msg->linear.x - (WIDTH/2.0 * msg->angular.z)) / Radius;
    // 右轮:
    _mjdata->ctrl[1] = (msg->linear.x + (WIDTH/2.0 * msg->angular.z)) / Radius; 
    // std::cout<<"左轮转速： "<< _mjdata->ctrl[0] <<"  右轮转速： "<<_mjdata->ctrl[1]<<std::endl;
//     int left_joint_id =
//     mj_name2id(_mjmodel, mjOBJ_JOINT, "left_joint");

// int right_joint_id =
//     mj_name2id(_mjmodel, mjOBJ_JOINT, "right_joint");

// int left_dof =
//     _mjmodel->jnt_dofadr[left_joint_id];

// int right_dof =
//     _mjmodel->jnt_dofadr[right_joint_id];

// std::cout
//     << "目标轮速："
//     << " left=" << _mjdata->ctrl[0]
//     << " right=" << _mjdata->ctrl[1]
//     << "，实际轮速："
//     << " left=" << _mjdata->qvel[left_dof]
//     << " right=" << _mjdata->qvel[right_dof]
//     << std::endl;
}

ControlNode::~ControlNode() {
    cmd_vel_sub.reset();
    delete _mjmodel;
    delete _mjdata;
}