#ifndef CONTROL_FRAME_H
#define CONTROL_FRAME_H

#include "componment.h"
#include "communicate.h"
#include "FSM/fsm.h"

class control_frame{
public:
    control_frame();

    void Run();
private:

    fsm*         _fsm;
    componment*  _comp;
    std::shared_ptr<communicate> _communicate;

    std::thread             spin_thread;

    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
    long long _start_time;
};


#endif