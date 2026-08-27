#ifndef FSM_H
#define FSM_H

#include"FSM/fsm_state.h"
#include "FSM/Collect_state.h"
#include "FSM/Nav_to_state.h"
#include "FSM/Detect_state.h"
#include "FSM/Inseption.h"
struct FSMStateList
{
    fsm_state      *     invalid;
    Detect_state*       _detect_state;
    Nav_to_state*       _nav_to_state;
    Collect_state*      _collect_state;
    Inseption*          _inspect_state;
};

class fsm
{
public:
    fsm(componment* comp);
    ~fsm();
    void initialize();
    void Run();
private:
    /* data */
    fsm_state * GetNextState(FSMStateName fsm_state_name);
    fsm_state* _current_state;
    fsm_state* _next_state;

    FSMStateName       _next_state_name;
    FSMMode            _mode; 
    long long          _start_time;
    
    componment * _fsm_comp;

    FSMStateList _fsm_state_list;
};






#endif

