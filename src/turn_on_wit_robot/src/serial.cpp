#include "serial.h"


MySerial::MySerial(const char* Serial_Name){
    this->serial_.init(Serial_Name,
        921600 ,
        itas109::ParityNone,
        itas109::DataBits8,
        itas109::StopOne);
        this->serial_.close();
        this->serial_.open();
        
        if(!this->serial_.isOpen()){
            printf("open fail--------- reason:%s\n",strerror(errno));
            this->serial_.close();
        }
}
int MySerial::GetReadBufferUsedLen(){
    return this->serial_.getReadBufferUsedLen(); 
}

int MySerial::SerialReciveData(void* data,int length){
    return this->serial_.readData(data,length);
}

void MySerial::SendData(const void* data,int length){                                /*固定发8byte*/ 
    this->serial_.writeData(data,length);
    rclcpp::sleep_for(std::chrono::milliseconds(2));
}

unsigned char MySerial::Check_Sum(unsigned char Count_Number,uint8_t *data,unsigned char mode)
{
  unsigned char check_sum=0,k;
  
  if(mode==0) //Receive data mode //接收数据模式
  {
   for(k=0;k<Count_Number;k++)
    {
     check_sum=check_sum^data[k]; //By bit or by bit //按位异或
     }
  }
  if(mode==1) //Send data mode //发送数据模式
  {
   for(k=0;k<Count_Number;k++)
    {
     check_sum=check_sum^data[k]; //By bit or by bit //按位异或
     }
  }
  return check_sum; //Returns the bitwise XOR result //返回按位异或结果
}

MySerial::~MySerial(){
    this->serial_.close();
}










