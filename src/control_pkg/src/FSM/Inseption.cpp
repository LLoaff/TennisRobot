#include "FSM/Inseption.h"

Inseption::Inseption(componment* comp):fsm_state(comp,FSMStateName::INSPECT)
{
    nextChangeState = FSMStateName::INSPECT;
}

void Inseption::Enter(){
    _fstate_comp->_stretch = 0;

    std::cout<<"Inspect mode  !!!"<<std::endl;
}

void Inseption::Run(){

    switch (_fstate_comp->_detect_mode){
        case DetectMode::NAV:
        _fstate_comp->_lowcmd->Update(0,0.5);
            break;
        case DetectMode::DETECT:
        _fstate_comp->_lowcmd->Update(0,0.5);

        default:
            break;
    }

    if(_fstate_comp->_detect_times >=  _fstate_comp->_inspection_times){
        switch (_fstate_comp->_detect_mode){
            case DetectMode::NAV:
                nextChangeState = FSMStateName::DETECT;
                break;
            case DetectMode::DETECT:
                nextChangeState = FSMStateName::COLLECT;
            default:
                break;
        }

        _fstate_comp->_detect_times = 0;
    }
}

void Inseption::Exit(){
    nextChangeState = FSMStateName::INSPECT;
}

FSMStateName Inseption::CheckChange(){
    if(nextChangeState == FSMStateName::DETECT){
        return nextChangeState;
    }
    else if(nextChangeState == FSMStateName::COLLECT){
        return nextChangeState;
    }
    return FSMStateName::INSPECT;
}

Inseption::~Inseption(){
}