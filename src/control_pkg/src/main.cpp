#include "rclcpp/rclcpp.hpp"
#include "control_frame.h"

control_frame* _frame;

int main(int argv,char ** argc){
    rclcpp::init(argv,argc);

    _frame = new control_frame();

    while(rclcpp::ok()){
        _frame->Run();
    }

    delete _frame;
    rclcpp::shutdown();
    return 0;
}



