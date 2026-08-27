#ifndef COMPONMENT_H
#define COMPONMENT_H

#include "math_tool.h"
#include "rclcpp/rclcpp.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "Low/lowcmd.h"
#include "FSM/FSM_Enum.h"

struct pid{
    float kp_width;
    float kp_size;
    float kd_width;
    float kd_size;

    float error_width;
    float error_size;
    float last_error_width;
    float last_error_size;
    float output_width;
    float output_size;

    float current_width;
    float current_size;
};


class componment{
public:
    componment();
    void NavSend();
    void NavCancer();
    Mat3x1 _cP;  // 网球 在 小车坐标系下的位置
    Mat3x1 _oC;  // 车 在 原点坐标系下的位置
    Mat3x1  _oP;  // 最终求出的网球 在全局坐标系下的位置；
    float  _yaw;
    
    float  _pixel_x;
    float  _pixel_y;
    float  _depth;

    float  _dt;

    float  _vx,_vw; // 线速度x  与角速度w 

    float  _detect_times; // 检测到球的次数

    struct pid _pid;
    int    _nav_to_flag;  // 0:无导航目标 ， 1: 有目标  2:到误差附近，取消导航
    float  _distance_remaining;
    float  des_x,des_y,des_z,des_ori_w,des_ori_x,des_ori_y,des_ori_z;

    DetectMode _detect_mode;
    float _inspection_times;
    float _detection_times;
    float _nav_threshold;
    float _detect_target_size;
    float _detect_target_width;
    float _camera_x;
    float _camera_y;
    float _camera_z;
    float _wheel_radius;
    float _wheel_distance;
    float _out_yaw_vel_max;
    float _out_distance_vel_max;
    float _wait_time;

    long long _start_detect_time;
    uint8_t _stretch;
    struct Imu _imu;
    struct Pcom _pcom;
    nav2_msgs::action::NavigateToPose::Goal goal_msg;
    std::shared_ptr<rclcpp::Node> _Ros2;
    lowcmd*                       _lowcmd;

};

#endif