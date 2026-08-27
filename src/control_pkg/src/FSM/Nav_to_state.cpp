#include "FSM/Nav_to_state.h"

Nav_to_state::Nav_to_state(componment*comp)
:fsm_state(comp,FSMStateName::NAV_TO){
}

void Nav_to_state::Enter(){
    std::cout<<"Nav_to mode !!!"<<std::endl;
    _fstate_comp->NavSend();
}

void Nav_to_state::Run(){
    // std::cout<<"_distance_remaining   "<<_fstate_comp->_distance_remaining<<std::endl;
    if(_fstate_comp->_distance_remaining > _fstate_comp->_nav_threshold && _fstate_comp->_distance_remaining<=999){
        // 正常导航
    }
    else if(_fstate_comp->_distance_remaining <= _fstate_comp->_nav_threshold && _fstate_comp->_distance_remaining > 0){
        _fstate_comp->NavCancer();
        nextChangeState = FSMStateName::COLLECT;
    }
}

void Nav_to_state::Exit(){
    nextChangeState = FSMStateName::NAV_TO;
}

FSMStateName Nav_to_state::CheckChange(){
    if(nextChangeState == FSMStateName::COLLECT){
        return FSMStateName::COLLECT;
    }
    return FSMStateName::NAV_TO;
}

Nav_to_state::~Nav_to_state(){
}
