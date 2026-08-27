#include "FSM/Collect_state.h"

Collect_state::Collect_state(componment*comp)
:fsm_state(comp,FSMStateName::COLLECT){
    // _fstate_comp->_pid.kp_width = 0.005;
    // _fstate_comp->_pid.kd_width = 0.001;

    // _fstate_comp->_pid.kp_size = 0.00015;
    // _fstate_comp->_pid.kd_size = 0.000009;
}

void Collect_state::Enter(){
    std::cout<<"Collect mode !!!"<<std::endl;
    // _start_time = getSystemTime();
    _fstate_comp->_stretch = 3;

    _fstate_comp->_start_detect_time = getSystemTime();
}

void Collect_state::Run(){
    
    switch (_fstate_comp->_detect_mode)
    {
    case DetectMode::NAV :
        NavMode_Run();
        break;
    case DetectMode::DETECT:
        DetecMode_Run();
        break;
    default:
        break;
    }
    std::cout<<"_fstate_comp->_pid.output_width: "<<_fstate_comp->_pid.output_width<<std::endl;
    std::cout<<"_fstate_comp->_pid.output_size: "<<_fstate_comp->_pid.output_size<<std::endl;
    std::cout<<"current_width: "<<_fstate_comp->_pid.current_width<<std::endl;
    std::cout<<"current_size: "<<_fstate_comp->_pid.current_size<<std::endl;
    std::cout<<"_detect_target_size: "<<_fstate_comp->_detect_target_size<<std::endl;
    std::cout<<"vx: "<<_fstate_comp->_vx<<std::endl;
    std::cout<<"vw: "<<_fstate_comp->_vw<<std::endl;
}

void Collect_state::ExcusseTime(){
    if(  getSystemTime() - _start_time > _fstate_comp->_wait_time){
        nextChangeState = FSMStateName::INSPECT;
    }
}

void Collect_state::NavMode_Run(){
    if(getSystemTime() - _fstate_comp->_start_detect_time >= 1.5* 1000000){
        _fstate_comp->_vx = 0;
        _fstate_comp->_vw = 0;
        _fstate_comp->_lowcmd->Update(_fstate_comp->_vx,_fstate_comp->_vw);
        nextChangeState = FSMStateName::INSPECT;
    }
    _fstate_comp->_detect_times = 0;
    _fstate_comp->_pid.error_width = _fstate_comp->_detect_target_width - _fstate_comp->_pid.current_width;
    _fstate_comp->_pid.error_size = _fstate_comp->_detect_target_size - _fstate_comp->_pid.current_size;

    _fstate_comp->_pid.output_width = _fstate_comp->_pid.kp_width * 
        _fstate_comp->_pid.error_width + _fstate_comp->_pid.kd_width * 
        (_fstate_comp->_pid.error_width - _fstate_comp->_pid.last_error_width);

    _fstate_comp->_pid.output_size = _fstate_comp->_pid.kp_size * 
        _fstate_comp->_pid.error_size + _fstate_comp->_pid.kd_size * 
        (_fstate_comp->_pid.error_size - _fstate_comp->_pid.last_error_size);

    _fstate_comp->_pid.last_error_width = _fstate_comp->_pid.error_width;
    _fstate_comp->_pid.last_error_size = _fstate_comp->_pid.error_size;

    if(_fstate_comp->_pid.output_width > _fstate_comp->_out_yaw_vel_max) _fstate_comp->_pid.output_width = _fstate_comp->_out_yaw_vel_max;
    else if(_fstate_comp->_pid.output_width < -_fstate_comp->_out_yaw_vel_max) _fstate_comp->_pid.output_width = -_fstate_comp->_out_yaw_vel_max;
    if(_fstate_comp->_pid.output_size > _fstate_comp->_out_distance_vel_max) _fstate_comp->_pid.output_size = _fstate_comp->_out_distance_vel_max;
    else if(_fstate_comp->_pid.output_size < -_fstate_comp->_out_distance_vel_max) _fstate_comp->_pid.output_size = -_fstate_comp->_out_distance_vel_max;

    _fstate_comp->_vx = _fstate_comp->_pid.output_size ;
    _fstate_comp->_vw = _fstate_comp->_pid.output_width ;
    // ExcusseTime();
    _fstate_comp->_lowcmd->Update(_fstate_comp->_vx,_fstate_comp->_vw);
}

void Collect_state::DetecMode_Run(){
    if(getSystemTime() - _fstate_comp->_start_detect_time >= 1.5* 1000000){
        _fstate_comp->_vx = 0;
        _fstate_comp->_vw = 0;
        _fstate_comp->_lowcmd->Update(_fstate_comp->_vx,_fstate_comp->_vw);
        nextChangeState = FSMStateName::INSPECT;
    }
    _fstate_comp->_detect_times = 0;
    _fstate_comp->_pid.error_width = _fstate_comp->_detect_target_width - _fstate_comp->_pid.current_width;
    _fstate_comp->_pid.error_size = _fstate_comp->_detect_target_size - _fstate_comp->_pid.current_size;

    _fstate_comp->_pid.output_width = _fstate_comp->_pid.kp_width * 
        _fstate_comp->_pid.error_width + _fstate_comp->_pid.kd_width * 
        (_fstate_comp->_pid.error_width - _fstate_comp->_pid.last_error_width);

    _fstate_comp->_pid.output_size = _fstate_comp->_pid.kp_size * 
        _fstate_comp->_pid.error_size + _fstate_comp->_pid.kd_size * 
        (_fstate_comp->_pid.error_size - _fstate_comp->_pid.last_error_size);

    _fstate_comp->_pid.last_error_width = _fstate_comp->_pid.error_width;
    _fstate_comp->_pid.last_error_size = _fstate_comp->_pid.error_size;

    if(_fstate_comp->_pid.output_width > _fstate_comp->_out_yaw_vel_max) _fstate_comp->_pid.output_width = _fstate_comp->_out_yaw_vel_max;
    else if(_fstate_comp->_pid.output_width < -_fstate_comp->_out_yaw_vel_max) _fstate_comp->_pid.output_width = -_fstate_comp->_out_yaw_vel_max;
    if(_fstate_comp->_pid.output_size > _fstate_comp->_out_distance_vel_max) _fstate_comp->_pid.output_size = _fstate_comp->_out_distance_vel_max;
    else if(_fstate_comp->_pid.output_size < -_fstate_comp->_out_distance_vel_max) _fstate_comp->_pid.output_size = -_fstate_comp->_out_distance_vel_max;

    _fstate_comp->_vx = _fstate_comp->_pid.output_size ;
    _fstate_comp->_vw = _fstate_comp->_pid.output_width ;
    _fstate_comp->_lowcmd->Update(_fstate_comp->_vx,_fstate_comp->_vw);
    
}

void Collect_state::Exit(){
    // 清空PID参数
    _fstate_comp->_pid.error_width = 0;
    _fstate_comp->_pid.last_error_width = 0;
    _fstate_comp->_pid.output_width = 0;

    _fstate_comp->_pid.error_size = 0;
    _fstate_comp->_pid.last_error_size = 0;
    _fstate_comp->_pid.output_size = 0;

    // 速度清零
    _fstate_comp->_vx = 0;
    _fstate_comp->_vw = 0;
    _fstate_comp->_lowcmd->Update(_fstate_comp->_vx,_fstate_comp->_vw);
    nextChangeState = FSMStateName::COLLECT;
}

FSMStateName Collect_state::CheckChange(){
    if(nextChangeState == FSMStateName::INSPECT){
        return FSMStateName::INSPECT;
    }
    return FSMStateName::COLLECT;
}

Collect_state::~Collect_state(){
    _fstate_comp->_vx = 0;
    _fstate_comp->_vw = 0;
    _fstate_comp->_lowcmd->Update(_fstate_comp->_vx,_fstate_comp->_vw);
}
