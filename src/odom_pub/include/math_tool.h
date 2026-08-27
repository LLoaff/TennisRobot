#ifndef MATH_TOOL
#define MATH_TOOL

#include <math.h>
#include <eigen3/Eigen/Dense>
#include <iostream>
#include <sys/time.h>
#include <iostream>
#include <unistd.h>

#define Wheel_Radius    0.0492
#define Wheel_Distance  0.2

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
    float angle[3];
    float _left_wheel_vel;
    float _right_wheel_vel;
};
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