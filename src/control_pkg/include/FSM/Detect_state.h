#ifndef DETECT_STATE_H
#define DETECT_STATE_H

#include "componment.h"
#include "FSM/FSM_Enum.h"
#include "FSM/fsm_state.h"

#define HEIGHT 480
#define WIDTH  640
class Detect_state : public fsm_state
{
public:
    Detect_state(componment *comp);
    ~Detect_state();

    void Enter() override;
    void Run() override;
    void Exit() override;
    FSMStateName CheckChange() override;

private:
    void Transform();

    Mat3x1* _cP;  // 网球 在 小车坐标系下的位置
    // Mat3x1* _oC;  // 车 在 原点坐标系下的位置
    Mat3x1*  _oP;  // 最终求出的网球 在全局坐标系下的位置；
    // float * _yaw; // 车的朝向角
    Mat3x1 _oPc; // 小车坐标系到原点的 平移矩阵
    Mat3x3 _oRc; // 小车坐标系到原点的 旋转矩阵
    Mat4x4 _oTc; // 小车坐标系到原点的 齐次矩阵

    float*  _pixel_x;
    float*  _pixel_y;
    float*  _depth;
    componment * _comp;
    float _fx,_fy; // 相机内参
    float _fovy = 45.0;
    float _camera_x,_camera_y; // 物体在相机的位置(像素)

    FSMStateName nextChangeState; // 这个状态下一个要切换的状态
};
#endif
