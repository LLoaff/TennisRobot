#ifndef NAV_TO_STATE_H
#define NAV_TO_STATE_H

#include "componment.h"
#include "FSM/FSM_Enum.h"
#include "FSM/fsm_state.h"

class Nav_to_state : public fsm_state
{
public:
    Nav_to_state(componment*comp);
    ~Nav_to_state();

    void Enter();
    void Run();
    void Exit();
    FSMStateName CheckChange();
private:
    FSMStateName nextChangeState; // 这个状态下一个要切换的状态
};

#endif

