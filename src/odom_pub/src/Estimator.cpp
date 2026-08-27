#include "math_tool.h"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "wit_imu_msgs/msg/imu.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include "tf2_ros/transform_broadcaster.h"
class Estimator:public rclcpp::Node
{
public:
    Estimator();
    void Run();
    void Odom_Update();
    long long _starttime;
    float _dt;  

private:
    void ImuCallback(const wit_imu_msgs::msg::Imu::SharedPtr msg);
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr _odom_pub;
    rclcpp::Subscription<wit_imu_msgs::msg::Imu>::SharedPtr _imu_sub;
    std::unique_ptr<tf2_ros::TransformBroadcaster> _tf_bro;

    Imu _imu;
    float _wheel_v;
    float _wheel_w;
    float _w;
    float _yaw;
    float _alpha;
    float x;
    float _y;

    Mat8x1 _x;      // 状态向量 px 、py、yaw、v、w、a、ba、bg
    Mat8x8 _F;      // 预测矩阵
    Mat8x8 _P;      // 协方差矩阵
    Mat8x8 _p;      // 先验估计协方差矩阵
    Mat8x8 _Q;      // 过程噪声
    Mat2x2 _Rwheel; // 轮速测量噪声
    Mat1x1 _Rgyro;  //陀螺仪测量噪声
    Mat1x1 _Racc;   //加速度计测量噪声
    Mat2x8 _H;      //测量矩阵
    Mat1x8 _Hgyro;      //测量矩阵
    Mat1x8 _Hacc;      //测量矩阵
    Mat8x8 _I;      // 单位矩阵

    Mat2x1 _zwheel;
    Mat2x1 _hwheel;
    Mat1x1 _zgyro;
    Mat1x1 _hgyro;
    Mat1x1 _zacc;
    Mat1x1 _hacc;
    // bool _isFirst;
};
Estimator::Estimator(): Node("odom_node"){
    _alpha = 0.3;
    
    _dt = 0.01;

    _x.setZero();
    _Q.setZero();
    _I.setIdentity();
    _P <<   0.01 ,0    ,0    ,0   ,0   ,0   ,0   ,0,
            0    ,0.01 ,0    ,0   ,0   ,0   ,0   ,0,
            0    ,0    ,0.01 ,0   ,0   ,0   ,0   ,0,
            0    ,0    ,0    ,0.1 ,0   ,0   ,0   ,0,
            0    ,0    ,0    ,0   ,0.1 ,0   ,0   ,0,
            0    ,0    ,0    ,0   ,0   ,0.1 ,0   ,0,
            0    ,0    ,0    ,0   ,0   ,0   ,0.1 ,0,
            0    ,0    ,0    ,0   ,0   ,0   ,0   ,0.1;

    _H << 0,  0,  0,  1,  0,  0,  0,  0,
          0,  0,  0,  0,  1,  0,  0,  0;
    _Hgyro<< 0,  0,  0,  0,  1,  0,  0,  1;
    _Hacc << 0,  0,  0,  0,  0,  1,  1,  0;
    _Q.diagonal()(0) = 0.001;
    _Q.diagonal()(1) = 0.001;
    _Q.diagonal()(2) = 0.001;
    _Q.diagonal()(3) = 0.005;
    _Q.diagonal()(4) = 0.005;
    _Q.diagonal()(5) = 0.005;
    _Q.diagonal()(6) = 0.0001;
    _Q.diagonal()(7) = 0.0001;
 // 越大越不信任
    _Rwheel<< 0.05 ,   0 ,
              0    , 0.0001;
    _Rgyro<< 0.01;
    _Racc << 0.4;
    _imu_sub = this->create_subscription<wit_imu_msgs::msg::Imu>("/imu",10,std::bind(&Estimator::ImuCallback, this, std::placeholders::_1));
    _odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("/odom",10);
    _tf_bro = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    // _isFirst = true;

}

void Estimator::Run(){
    _F << 1,0, -(_x(3)*_dt + _x(5)*_dt*_dt/2.0)*sin(_x(2)) , _dt*cos(_x(2)), 0 ,_dt*_dt*cos(_x(2))/2,0,0,
          0,1,  (_x(3)*_dt + _x(5)*_dt*_dt/2.0)*cos(_x(2)) , _dt*sin(_x(2)), 0 ,_dt*_dt*sin(_x(2))/2,0,0,
          0,0,                      1                      ,        0      ,_dt,        0           ,0,0,
          0,0,                      0                      ,        1      , 0 ,       _dt          ,0,0,
          0,0,                      0                      ,        0      , 1 ,        0           ,0,0,
          0,0,                      0                      ,        0      , 0 ,        1           ,0,0,
          0,0,                      0                      ,        0      , 0 ,        0           ,1,0,
          0,0,                      0                      ,        0      , 0 ,        0           ,0,1;
    // 预测x：
    _x(0) = _x(0) + _x(3) * cos(_x(2)) * _dt + 0.5 * _x(5) * cos(_x(2)) * _dt * _dt;
    _x(1) = _x(1) + _x(3) * sin(_x(2)) * _dt + 0.5 * _x(5) * sin(_x(2)) * _dt * _dt;
    // _x(2) = _x(2) + _x(4) * _dt;
    _x(2) = (_imu.angle[2])* M_PI / 180.0;
    // _x(2) = (_imu.angle[2] - _initial_yaw);

    _x(3) = _x(3)  + _x(5)  * _dt;
    _x(4) = _x(4);
    _x(5) = _x(5);
    _x(6) = _x(6);
    _x(7) = _x(7);
    // 车体速度转换： 
    float v_left = _imu._left_wheel_vel   * Wheel_Radius;
    float v_right = _imu._right_wheel_vel * Wheel_Radius;
    _wheel_v = (v_left + v_right)/2;
    _wheel_w = (v_right - v_left)/Wheel_Distance;

    _p = _F * _P * _F.transpose() + _Q;

    // 修正更新
    _zwheel << _wheel_v,_wheel_w;
    _hwheel << _x(3),_x(4);
    // 测量的减去估计的
    Mat2x1 r = _zwheel - _hwheel;

    Mat2x2 S = _H * _p * _H.transpose() + _Rwheel;
    Mat8x2 K = _p * _H.transpose() * S.inverse();
    _x = _x + K*r;
    _P = (_I - K*_H)*_p;

    // // 陀螺仪:
    // _zgyro << _imu._gyro_z; // imu测量得到的z角速度
    // _hgyro << _x(4) + _x(7);
    // Mat1x1 r_gryo = _zgyro - _hgyro;
    // Mat1x1 S_gyro = _Hgyro * _P * _Hgyro.transpose() + _Rgyro;
    // Mat8x1 K_gyro = _P * _Hgyro.transpose() * S_gyro.inverse();
    // _x = _x + K_gyro*r_gryo;
    // _P = (_I - K_gyro*_Hgyro)*_P;

    // 加速度：
    _zacc << _imu._acc_x;
    _hacc << _x(5) + _x(6);
    Mat1x1 r_acc = _zacc - _hacc;
    Mat1x1 S_acc = _Hacc * _P * _Hacc.transpose() + _Racc;   
    Mat8x1 K_acc = _P * _Hacc.transpose() * S_acc.inverse();
    _x = _x + K_acc*r_acc;
    _P = (_I - K_acc*_Hacc)*_P;


    // _x(2) = atan2(sin(_x(2)), cos(_x(2)));

    // std::cout<<"_x: "<<_x(0)<<std::endl;
    // std::cout<<"_y: "<<_x(1)<<std::endl;
    // std::cout<<"_yaw: "<<_x(2)<<std::endl;
    // std::cout<<"_w: "<<_x(4)<<std::endl;
    // std::cout << "dt: " << _dt << std::endl;
    // std::cout << "wheel_w: " << _wheel_w << std::endl;
    // std::cout << "gyro_z: " << _imu._gyro_z << std::endl;
    
    // std::cout << "gyro_z: " << _imu._gyro_z << " \n " << std::endl;

    // std::cout<<"dt: "<<_dt<<std::endl;
}

void Estimator::Odom_Update(){
    nav_msgs::msg::Odometry odom_msg;
    rclcpp::Time now;
    now = this->now();
    tf2::Quaternion q;
    odom_msg.header.stamp = now;
    odom_msg.header.frame_id = "odom";
    odom_msg.child_frame_id = "base_link";
    odom_msg.pose.pose.position.x = _x(0);
    odom_msg.pose.pose.position.y = _x(1);
    odom_msg.pose.pose.position.z = 0;
    
    q.setRPY(0,0,_x(2));
    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();

    odom_msg.twist.twist.angular.x = 0;
    odom_msg.twist.twist.angular.y = 0;
    odom_msg.twist.twist.angular.z = _x(4);

    odom_msg.twist.twist.linear.x = _x(3);
    odom_msg.twist.twist.linear.y = 0;
    odom_msg.twist.twist.linear.z = 0;


    // tf变换数据处理
    geometry_msgs::msg::TransformStamped tfs;
    tfs.header.stamp = now;
    tfs.header.frame_id = "odom";
    tfs.child_frame_id = "base_link";
    tfs.transform.translation.x = odom_msg.pose.pose.position.x;
    tfs.transform.translation.y = odom_msg.pose.pose.position.y;
    tfs.transform.translation.z = odom_msg.pose.pose.position.z;
    tfs.transform.rotation.x = odom_msg.pose.pose.orientation.x;
    tfs.transform.rotation.y = odom_msg.pose.pose.orientation.y;
    tfs.transform.rotation.z = odom_msg.pose.pose.orientation.z;
    tfs.transform.rotation.w = odom_msg.pose.pose.orientation.w;

    _tf_bro->sendTransform(tfs);
    _odom_pub->publish(odom_msg);
}

void Estimator::ImuCallback(const wit_imu_msgs::msg::Imu::SharedPtr msg){
    _imu._acc_x = msg->linear_acceleration.x;
    _imu._acc_y = msg->linear_acceleration.y;
    _imu._acc_z = msg->linear_acceleration.z;
    _imu.angle[0]  = msg->angle[0];
    _imu.angle[1] = msg->angle[1];
    _imu.angle[2] = msg->angle[2];

    _imu._left_wheel_vel = msg->wheel_velocity[0];
    _imu._right_wheel_vel = msg->wheel_velocity[1];

}



int main(int argc, char const *argv[])
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<Estimator>();
    while(rclcpp::ok()){
        node->_starttime = getSystemTime();
        rclcpp::spin_some(node);

        node->Run();
        node->Odom_Update();
        absoluteWait(node->_starttime, (long long)(node->_dt * 1000000)); 

    }
    rclcpp::shutdown();
    return 0;
}
