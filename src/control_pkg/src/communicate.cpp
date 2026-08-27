#include "communicate.h"

communicate::communicate(componment* comp)
:Node("control_node"),_cP(&comp->_cP),_oC(&comp->_oC),_oP(&comp->_oP),
_yaw(&comp->_yaw),_pixel_x(&comp->_pixel_x),_pixel_y(&comp->_pixel_y),
_depth(&comp->_depth),_comp(comp){
    this->declare_parameter("Detect_mode",static_cast<int>(DetectMode::NAV));
    this->declare_parameter("Inspection_times",1.0);
    this->declare_parameter("Detection_times",3.0);
    this->declare_parameter("Nav_threshold",0.45);
    this->declare_parameter("Detect_target_size",24000.0);
    this->declare_parameter("Detect_target_width",320.0);
    this->declare_parameter("Camera_x",0.06);
    this->declare_parameter("Camera_y",0.0);
    this->declare_parameter("Camera_z",0.09);
    this->declare_parameter("Wheel_radius",0.0492);
    this->declare_parameter("Wheel_distance",0.2);
    this->declare_parameter("Out_yaw_vel_max",5.5);
    this->declare_parameter("Out_distance_vel_max",0.45);
    this->declare_parameter("kp_yaw",0.006);
    this->declare_parameter("kd_yaw",0.001);
    this->declare_parameter("kp_distance",0.000035);
    this->declare_parameter("kd_distance",0.0000009);

    int detect_mode;double value;
    this->get_parameter("Detect_mode",detect_mode);
    _comp->_detect_mode = static_cast<DetectMode>(detect_mode);
    this->get_parameter("Inspection_times",value);
    _comp->_inspection_times = value;
    this->get_parameter("Detection_times",value);
    _comp->_detection_times = value;
    this->get_parameter("Nav_threshold",value);
    _comp->_nav_threshold = value;
    this->get_parameter("Detect_target_size",value);
    _comp->_detect_target_size = value;
    this->get_parameter("Detect_target_width",value);
    _comp->_detect_target_width = value;
    this->get_parameter("Camera_x",value);
    _comp->_camera_x = value;
    this->get_parameter("Camera_y",value);
    _comp->_camera_y = value;
    this->get_parameter("Camera_z",value);
    _comp->_camera_z = value;
    this->get_parameter("Wheel_radius",value);
    _comp->_wheel_radius = value;
    this->get_parameter("Wheel_distance",value);
    _comp->_wheel_distance = value;
    this->get_parameter("Out_yaw_vel_max",value);
    _comp->_out_yaw_vel_max = value;
    this->get_parameter("Out_distance_vel_max",value);
    _comp->_out_distance_vel_max = value;
    this->get_parameter("Wait_time",value);
    _comp->_wait_time = value;
    this->get_parameter("kp_yaw",value);
    _comp->_pid.kp_width = value;
    this->get_parameter("kd_yaw",value);
    _comp->_pid.kd_width = value;
    this->get_parameter("kp_distance",value);
    _comp->_pid.kp_size = value;
    this->get_parameter("kd_distance",value);
    _comp->_pid.kd_size = value;

    _odom_sub = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",10,std::bind(&communicate::OdomCallBack, this, std::placeholders::_1)
    );
    _detec_sub = this->create_subscription<vision_msgs::msg::Detection3DArray>(
        "/tennis_ball/detections",10,std::bind(&communicate::DetecCallBack, this, std::placeholders::_1)
    );
    
    _stretch_pub = this->create_publisher<std_msgs::msg::UInt8>("stretch",10);

    _nav_pub = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(this, "/navigate_to_pose");

    send_goal_options.goal_response_callback =std::bind(&communicate::GoalResponseCallback,
        this,std::placeholders::_1);
    
    send_goal_options.feedback_callback =std::bind(&communicate::FeedbackCallback,
        this,std::placeholders::_1,std::placeholders::_2);

    send_goal_options.result_callback =std::bind(&communicate::ResultCallback,this,std::placeholders::_1);
}
void communicate::update_stretch(uint8_t msg){
    std_msgs::msg::UInt8 pubmsg;
    pubmsg.data = msg;
    _stretch_pub->publish(pubmsg);
}

void communicate::OdomCallBack(const nav_msgs::msg::Odometry::SharedPtr msg){
    (*_oC)(0) = msg->pose.pose.position.x;
    (*_oC)(1) = msg->pose.pose.position.y;
    (*_oC)(2) = msg->pose.pose.position.z;
    Mat4x1 q;
    Mat3x3 R;
    q(0) = msg->pose.pose.orientation.w;
    q(1) = msg->pose.pose.orientation.x;
    q(2) = msg->pose.pose.orientation.y;
    q(3) = msg->pose.pose.orientation.z;
    R = Quat2RotMat(q); // 
    (*_yaw) = rotMatToRPY(R)(2);
}

void communicate::DetecCallBack(const vision_msgs::msg::Detection3DArray::SharedPtr msg){
    auto isdepthnan = msg->detections[0].bbox.center.position.z;
    if (!std::isfinite(isdepthnan)) {
        return;
    }
    *_pixel_x = msg->detections[0].bbox.center.position.x;
    *_pixel_y = msg->detections[0].bbox.center.position.y;
    *_depth = msg->detections[0].bbox.center.position.z;
    
    _comp->_pid.current_width = *_pixel_x;
    _comp->_pid.current_size = msg->detections[0].bbox.size.x * msg->detections[0].bbox.size.y;
    _comp->_detect_times++;
    _comp->_start_detect_time = getSystemTime();
}

void communicate::GoalResponseCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr &goal_handle){
    if (goal_handle) {
        std::cout<<" Nav2 接受目标 "<<std::endl;
    }
    else{
        std::cout<<" Nav2 拒绝目标 !!!!!"<<std::endl;
    }
}

void communicate::FeedbackCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr goal_handle,const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback){
    (void)goal_handle;
    // std::cout<<"距离目标还剩： "<<feedback->distance_remaining<<std::endl;
    _comp->_distance_remaining = feedback->distance_remaining;
    // std::cout<<" Nav2 赋值结果：  "<<feedback->distance_remaining <<std::endl;

}

void communicate::ResultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult &result){
    switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
            std::cout<<"导航成功，到达目标"<<std::endl;
            break;
        case rclcpp_action::ResultCode::ABORTED:
            std::cout<<"导航失败，被 Nav2 中止"<<std::endl;
            break;
        case rclcpp_action::ResultCode::CANCELED:
            std::cout<<"导航目标被取消"<<std::endl;
            _comp->_lowcmd->Update(0,0); // 把导航残留的速度清零
            break;
        default:
            std::cout<<"未知导航结果"<<std::endl;
            break;
    }
}

void communicate::Run(){
    if(_comp->_nav_to_flag == 1){
        _comp->_nav_to_flag = 0;
        _comp->goal_msg.pose.header.frame_id = "odom";
        _comp->goal_msg.pose.header.stamp = rclcpp::Time(0);
        _comp->goal_msg.pose.pose.position.x = _comp->des_x;
        _comp->goal_msg.pose.pose.position.y = _comp->des_y;
        _comp->goal_msg.pose.pose.position.z = 0.0;

        _comp->goal_msg.pose.pose.orientation.x = 0.0;
        _comp->goal_msg.pose.pose.orientation.y = 0.0;
        _comp->goal_msg.pose.pose.orientation.z = 0.0;
        _comp->goal_msg.pose.pose.orientation.w = 1.0;
        _nav_pub->async_send_goal(_comp->goal_msg,send_goal_options);
        std::cout<<"目标x: "<<_comp->des_x<<"目标y: "<<_comp->des_y<<std::endl;
    }
    else if(_comp->_nav_to_flag ==2){
        _comp->_nav_to_flag = 0;
        _nav_pub->async_cancel_all_goals();
    }
    // this->Odom_Update();
}



double communicate::get_simulation_dt(){
    rclcpp::Time now_time = this->now();

    if(now_time.nanoseconds() == 0){
        return 0.0;   // /clock 还没来
    }

    static bool first = true;
    static rclcpp::Time last_time = now_time;
#define Target_Width    320

    if(first){
        last_time = now_time;
        first = false;
        return 0.0;
    }

    double dt = (now_time - last_time).seconds();
    last_time = now_time;

    if(dt <= 0.0 || dt > 0.1){
        return 0.0;
    }

    return dt;
}
