#ifndef MATH_TOOL
#define MATH_TOOL

#include <math.h>
#include <eigen3/Eigen/Dense>
#include <iostream>
#include <sys/time.h>
#include <iostream>
#include <unistd.h>

// #define _threshold_     0.15      // Nav_to状态下，距离目标点小于_threshold_米时，取消导航
// #define Target_Size     43500

// // #define Target_Width    320
// #define Target_Width    440

// #define Camera_x        0.0
// #define Camera_y        0.1
// #define Camera_z        0.19

// // #define Wheel_Radius    0.0475
// // #define Wheel_Distance  0.26
// // #define Wheel_Radius    0.0984
// #define Wheel_Radius    0.0492
// #define Wheel_Distance  0.2

// #define Out_width_max    3.5
// #define Out_size_max     0.45
// #define Wait_time        0*1000000      // collect状态下，等待Wait_time秒后，切换到inspect状态
using Mat3x3 = typename Eigen::Matrix<float,3,3>;
using Mat3x1 = typename Eigen::Matrix<float,3,1>;
using Mat4x4 = typename Eigen::Matrix<float,4,4>;
using Mat4x1 = typename Eigen::Matrix<float,4,1>;
using Mat1x8 = typename Eigen::Matrix<float,1,8>;
using Mat8x1 = typename Eigen::Matrix<float,8,1>;
using Mat8x2 = typename Eigen::Matrix<float,8,2>;
using Mat8x8 = typename Eigen::Matrix<float,8,8>;
using Mat1x1 = typename Eigen::Matrix<float,1,1>;
using Mat2x2 = typename Eigen::Matrix<float,2,2>;
using Mat2x8 = typename Eigen::Matrix<float,2,8>;
using Mat2x1 = typename Eigen::Matrix<float,2,1>;
struct Imu{
    float _acc_x;
    float _acc_y;
    float _acc_z;
    float _gyro_x;
    float _gyro_y;
    float _gyro_z;
    float _left_wheel_vel;
    float _right_wheel_vel;
};
struct Pcom{
    float x=0;
    float y=0;
    float z=0;
    float roll=0;
    float pitch=0;
    float yaw=0;

    float vx=0;
    float vy=0;
    float vw=0;
};
inline Mat3x3 rotz(float yaw){

    Mat3x3 temp;
    temp<< cos(yaw),-sin(yaw),0,
           sin(yaw), cos(yaw),0,
           0       , 0       ,1;

    return temp;
}

inline Mat3x3 roty(float pitch){
    Mat3x3 temp;
    temp<< cos(pitch) , 0 , sin(pitch),
                0     , 1 ,     0     ,
           -sin(pitch), 0 , cos(pitch);

    return temp;
}

inline Mat3x3 rotx(float roll){
    Mat3x3 temp;
    temp<< 1,    0      ,     0     ,
           0, cos(roll) , -sin(roll),
           0, sin(roll) ,  cos(roll);

    return temp;
}

// 获得旋转矩阵
inline Mat3x3 GetR(float roll,float pitch,float yaw){

    Mat3x3 temp;
    temp = rotz(yaw) * roty(pitch) * rotx(roll);
    return temp;
}


/* 四元数转旋转矩阵 */
inline Eigen::Matrix<float, 3, 3>Quat2RotMat(Eigen::Matrix<float, 4, 1> q){
    float e0 = q(0);
    float e1 = q(1);
    float e2 = q(2);
    float e3 = q(3);
    Eigen::Matrix<float, 3, 3> R;
    R << 1 - 2 * (e2 * e2 + e3 * e3), 2 * (e1 * e2 - e0 * e3),
            2 * (e1 * e3 + e0 * e2), 2 * (e1 * e2 + e0 * e3),
            1 - 2 * (e1 * e1 + e3 * e3), 2 * (e2 * e3 - e0 * e1),
            2 * (e1 * e3 - e0 * e2), 2 * (e2 * e3 + e0 * e1),
            1 - 2 * (e1 * e1 + e2 * e2);
    return R;
}

/* 旋转矩阵转欧拉角 */
inline Eigen::Matrix<float, 3, 1> rotMatToRPY(const Eigen::Matrix<float, 3, 3>& R) {
    Eigen::Matrix<float, 3, 1> rpy;
    rpy(0) = atan2(R(2,1),R(2,2));
    rpy(1) = asin(-R(2,0));
    rpy(2) = atan2(R(1,0),R(0,0));
    return rpy;
}

inline long long getSystemTime(){
    struct timeval t;  
    gettimeofday(&t, NULL);
    return 1000000 * t.tv_sec + t.tv_usec;  
}

//等待函数，微秒级，从startTime开始等待waitTime微秒
inline void absoluteWait(long long startTime, long long waitTime){
    if(getSystemTime() - startTime > waitTime){
        std::cout << "[WARNING] The waitTime=" << waitTime << " of function absoluteWait is not enough!" << std::endl
        << "The program has already cost " << getSystemTime() - startTime << "us." << std::endl;
    }
    while(getSystemTime() - startTime < waitTime){
        usleep(50);
    }
}


#endif