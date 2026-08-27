#ifndef INSEPTION_H
#define INSEPTION_H

#include "FSM/FSM_Enum.h"
#include "FSM/fsm_state.h"

class Inseption:public fsm_state
{
public:
    Inseption(componment* comp);
    ~Inseption();

    void Enter() override;
    void Run() override;
    void Exit() override;
    FSMStateName CheckChange() override;
private:
    FSMStateName nextChangeState; // 这个状态下一个要切换的状态
};





#endif