#ifndef COMMUNICATE_H
#define COMMUNICATE_H

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "math_tool.h"
#include "wit_imu_msgs/msg/imu.hpp"
#include "FSM/FSM_Enum.h"
#include "std_msgs/msg/u_int8.hpp"
#include "componment.h"
class communicate:public rclcpp::Node{
public:

    communicate(componment* comp);
    void Run();
    double get_simulation_dt();
    void update_stretch(uint8_t msg);
private:
    void OdomCallBack(const nav_msgs::msg::Odometry::SharedPtr msg);
    void DetecCallBack(const vision_msgs::msg::Detection3DArray::SharedPtr msg);
    void StretchCallBack(const std_msgs::msg::UInt8::SharedPtr msg);

    void GoalResponseCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr &goal_handle);
    void FeedbackCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr goal_handle,const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback);
    void ResultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult &result);
    Mat3x1* _cP;  // 网球 在 小车坐标系下的位置
    Mat3x1* _oC;  // 车 在 原点坐标系下的位置
    Mat3x1* _oP;  // 最终求出的网球 在全局坐标系下的位置；
    float * _yaw;

    float*  _pixel_x;
    float*  _pixel_y;
    float*  _depth;

    componment* _comp;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _odom_sub;
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr _detec_sub;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr _stretch_pub;

    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr _nav_pub;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions send_goal_options;
    
};

#endif