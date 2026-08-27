#include "componment.h"

componment::componment(){

    _cP.setZero();
    _oC.setZero();
    _oP.setZero();
    _detect_times = 0;
    _nav_to_flag = 0;
    _distance_remaining = 999;

    _lowcmd = new lowcmd();
    // std::cout<<"dt: "<<_dt<<std::endl;

}

void componment::NavSend(){
    _distance_remaining = 999;
    _nav_to_flag = 1;
    des_x = _oP(0);
    des_y = _oP(1);
}

void componment::NavCancer(){
    _nav_to_flag = 2;
    
    // _has_nav_feedback = false;
}
