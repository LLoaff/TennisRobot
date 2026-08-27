#ifndef FSM_STATE_H
#define FSM_STATE_H

#include "FSM/FSM_Enum.h"
#include "componment.h"

class fsm_state
{
public:
    fsm_state(componment* comp,FSMStateName fsm_state_name);
    ~fsm_state();

    virtual  void Enter(void)=0; 
    virtual  void Run(void)=0;  
    virtual  void Exit(void)=0;  
    virtual  FSMStateName CheckChange(void){return FSMStateName::INVALID;};  

    FSMStateName      _state_name;

    componment*     _fstate_comp;

private:

};





#endif
