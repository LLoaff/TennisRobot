#include "FSM/Detect_state.h"

Detect_state::Detect_state(componment* comp)
: fsm_state(comp,FSMStateName::DETECT),_cP(&comp->_cP),_oP(&comp->_oP),_pixel_x(&comp->_pixel_x),
_pixel_y(&comp->_pixel_y),_comp(comp),
_depth(&comp->_depth){

    _oPc.setZero();
    _oRc.setZero();
    _oTc.setZero();

    // float fovy_rad = _fovy * M_PI / 180.0f;
    
    // _fy = HEIGHT / (2 * tan( fovy_rad / 2.0));
    // _fx = _fy;
    // _camera_x = WIDTH / 2.0;
    // _camera_y = HEIGHT / 2.0;

    _fx = 575.4597;
    _fy = 574.2618;
    _camera_x = 307.9747;
    _camera_y = 259.3436;
}

void Detect_state::Enter(){
    std::cout<<"Detect mode !!!"<<std::endl;
}

void Detect_state::Run(){
    _fstate_comp->_lowcmd->Update(0,0.0); // 速度全置0

    // 构造其次变换矩阵oTc
    _oRc = GetR(0.f,0.f,_comp->_pcom.yaw);
    // std::cout<<"_oRc: \n"<<_oRc<<std::endl;

    // _oPc = *_oC;
    _oPc << _comp->_pcom.x ,_comp->_pcom.y,_comp->_pcom.z;
    // std::cout<<"_oPc: \n"<<_oPc<<std::endl;

    _oTc.block(0,0,3,3) = _oRc;
    _oTc.block(0,3,3,1) = _oPc;
    _oTc(3,3) = 1;

    // std::cout<<"_oTc: \n"<<_oTc<<std::endl;
    // 把像素单位转为国际单位 m , 以及坐标系的处理
    Transform();

    // 构建平移矩阵
    Mat4x1 cp;
    cp.setZero();
    cp.block(0,0,3,1) = *_cP;
    cp(3,0) = 1;
    *_oP = (_oTc * cp).block(0,0,3,1);

    // std::cout<<"小车的全局平移坐标 _oC: \n"<<*_oC<<std::endl;
    // std::cout<<"小车的全局平移坐标 x: \n"<< _comp->_pcom.x <<" y: "<< _comp->_pcom.y <<std::endl;
    // std::cout<<"小车_yaw: \n"<<_comp->_pcom.yaw<<std::endl;
    // std::cout<<"网球的全局平移坐标 _oP: \n"<<*_oP<<std::endl;
    if( _fstate_comp->_detect_times >= _fstate_comp->_detection_times ){
        nextChangeState = FSMStateName::NAV_TO;
        _fstate_comp->_detect_times = 0;
    }
}

void Detect_state::Exit(){
    nextChangeState = FSMStateName::DETECT;
}

FSMStateName Detect_state::CheckChange(){
    if(nextChangeState == FSMStateName::NAV_TO){
        return FSMStateName::NAV_TO;
    }
    return FSMStateName::DETECT;
}

void Detect_state::Transform(){
    float x_m = (_camera_x - (*_pixel_x)) *(*_depth) / _fx;
    float y_m = (_camera_y - (*_pixel_y)) *(*_depth) / _fy;
    // 对网球坐标处理 ，相机获取的x、y、深度，对应全局坐标下的 y、z、x
    (*_cP)(0) = (*_depth)+ _fstate_comp->_camera_x;
    (*_cP)(1) = x_m + _fstate_comp->_camera_y;
    (*_cP)(2) = y_m + _fstate_comp->_camera_z;
}

Detect_state::~Detect_state(){

}