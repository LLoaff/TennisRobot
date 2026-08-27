#ifndef COLLECT_STATE_H
#define COLLECT_STATE_H

#include "componment.h"
#include "FSM/FSM_Enum.h"
#include "FSM/fsm_state.h"

class Collect_state : public fsm_state
{
public:
    Collect_state(componment*comp);
    ~Collect_state();

    void Enter();
    void Run();
    void Exit();
    FSMStateName CheckChange();

private:
    void NavMode_Run();
    void DetecMode_Run();
    void ExcusseTime();
    FSMStateName nextChangeState; // 这个状态下一个要切换的状态
    long long _start_time;
};
#endif

