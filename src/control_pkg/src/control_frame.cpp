#include "control_frame.h"

control_frame::control_frame(){
    
    _comp = new componment(); 
    _comp->_dt = 0.01;  // 100hz

    _fsm = new fsm(_comp);

    _communicate = std::make_shared<communicate>(_comp);

    executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(_communicate);
    spin_thread = std::thread([this](){
            // cpu_set_t cpuset;
            // CPU_ZERO(&cpuset);
            // CPU_SET(0, &cpuset);
            // CPU_SET(1, &cpuset);
            // CPU_SET(2, &cpuset);
            // pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
            executor->spin(); // 子线程在这里阻塞
    });

    // std::cout<<" control inition finished \n"<<std::endl;
}

void control_frame::Run(){
    _start_time = getSystemTime();
    _fsm->Run();
    _communicate->Run();
    _communicate->update_stretch(_comp->_stretch);
    absoluteWait(_start_time, (long long)(_comp->_dt * 1000000)); 
}
