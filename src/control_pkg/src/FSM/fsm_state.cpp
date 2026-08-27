#include "FSM/fsm_state.h"

fsm_state::fsm_state(componment* comp,FSMStateName fsm_state_name){
    _fstate_comp = comp;
    _state_name = fsm_state_name;
}

fsm_state::~fsm_state(){
}
