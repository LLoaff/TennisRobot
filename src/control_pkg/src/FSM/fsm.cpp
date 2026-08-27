#include "FSM/fsm.h"

fsm::fsm(componment* comp):_fsm_comp(comp){

    _fsm_state_list.invalid = NULL;
    _fsm_state_list._detect_state = new Detect_state(comp);
    _fsm_state_list._nav_to_state = new Nav_to_state(comp);
    _fsm_state_list._collect_state = new Collect_state(comp);
    _fsm_state_list._inspect_state = new Inseption(comp);
    initialize();
}

void fsm::initialize(){
    _current_state = _fsm_state_list._inspect_state;
    // _current_state = _fsm_state_list._collect_state;

    _current_state->Enter();
    _next_state = _current_state;
    _mode = FSMMode::NORMAL;
}

void fsm::Run(){

    if(_mode == FSMMode::NORMAL){
        _current_state->Run();          // 当前 状态执行一次run 

        _next_state_name = _current_state->CheckChange();
        // std::cout<<"_next_state_name  " << (int)_next_state_name <<std::endl;

        if(_next_state_name != _current_state->_state_name){   

            _mode = FSMMode::CHANGE;
            
            _next_state = GetNextState(_next_state_name);       // GetNextState函数会根据_next_state_name的enum值，返回 _fsm_state_list下不同的地址
            
        }

    }

    else if(_mode == FSMMode::CHANGE){
        _current_state->Exit();
        _current_state = _next_state;
        _current_state->Enter();

        _mode = FSMMode::NORMAL;
        _current_state->Run();
    }

}

fsm_state * fsm::GetNextState(FSMStateName fsm_state_name){
    switch (fsm_state_name)
    {
    case FSMStateName::INVALID:
        return _fsm_state_list.invalid;
        break;
    case FSMStateName::DETECT:
        return _fsm_state_list._detect_state;
    case FSMStateName::INSPECT:
        return _fsm_state_list._inspect_state;
    case FSMStateName::COLLECT:
        return _fsm_state_list._collect_state;
    case FSMStateName::NAV_TO:
        return _fsm_state_list._nav_to_state;

    default:
        break;
    }
    return _fsm_state_list.invalid;
}

fsm::~fsm(){
    delete _fsm_state_list._detect_state;
    delete _fsm_state_list._nav_to_state;
    delete _fsm_state_list._collect_state;
    delete _fsm_state_list._inspect_state;
}
