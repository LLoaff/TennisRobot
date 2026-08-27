#ifndef SERIAL_H
#define SERIAL_H

#include "CSerialPort/SerialPort.h"
#include "rclcpp/rclcpp.hpp"
#include <errno.h>


class MySerial {
public:
    /**
     * @brief 构造函数，初始化并打开串口
     * @param Serial_Name 串口设备名，如 "/dev/ttyTHS1"
     */
    MySerial(const char* Serial_Name); // 建议将参数改为 const char*
    /**
     * @brief 发送数据
     * @param data 指向要发送数据的指针
     */
    void SendData(const void* data,int length);
    int GetReadBufferUsedLen();
    int SerialReciveData(void* data,int length);
    // void ReciveInterrup();

    // XOR 校验函数  Count_Number：长度   mode: 0:接收数据模式 1:发送数据模式
    unsigned char Check_Sum(unsigned char Count_Number,uint8_t *data,unsigned char mode);
    ~MySerial();

private:
    itas109::CSerialPort serial_;
};

#endif



