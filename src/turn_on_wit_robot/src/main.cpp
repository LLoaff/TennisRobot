#include "rclcpp/rclcpp.hpp"
#include "serial.h"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include <eigen3/Eigen/Dense>
#include "wit_imu_msgs/msg/imu.hpp"

using namespace std;
#define VEL_TOPIC_NAME "cmd_vel"
#define STRE_TOPIC_NAME "stretch"
#define BASE_USART_NAME "/dev/serial/by-path/platform-xhci-hcd.2.auto-usb-0:1.4:1.0-port0" // 串口名称
#define SEND_DATA_L 14 // 发送数据长度
#define SEND_HEAD 0x7B // 帧头
#define SEND_END 0x7D // 帧尾
#define IF_DEBUG 0  // 是否打印调试信息,1:是  0：否
#define Wheel_Raduis    0.0492  // 9.84cm
#define Wheel_Distance  0.2
#define RECV_DATA_L 34 //数据接收缓存
#define IMU_FRAME "imu_link"
struct Imu{
    float _acc_x;
    float _acc_y;
    float _acc_z;
    float _gyro_x;
    float _gyro_y;
    float _gyro_z;
    float roll;
    float pitch;
    float yaw;
    float _left_wheel_vel;
    float _right_wheel_vel;
};
class BaseContrl : public rclcpp::Node
{
public:
    BaseContrl();
    ~BaseContrl();
private:
    void Control(const geometry_msgs::msg::Twist::SharedPtr msg);
    void Stretch(const std_msgs::msg::UInt8::SharedPtr msg);
    void timer_callback();

    MySerial * _myserial;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_suber_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr stretch_suber_;
    rclcpp::Publisher<wit_imu_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::TimerBase::SharedPtr _timer;
    vector<uint8_t> send_data;
    std::vector<uint8_t> recv_buffer;

    uint8_t stretch;
    struct Imu _imu;
};

BaseContrl::BaseContrl():Node("BaseContrl")
{
    this->_myserial = new(MySerial)(BASE_USART_NAME);

    this->cmd_suber_ = this->create_subscription<geometry_msgs::msg::Twist>(
        VEL_TOPIC_NAME,10,std::bind(&BaseContrl::Control,this,std::placeholders::_1));

    this->stretch_suber_ = this->create_subscription<std_msgs::msg::UInt8>(
        STRE_TOPIC_NAME,10,std::bind(&BaseContrl::Stretch,this,std::placeholders::_1));
    imu_pub_ = this->create_publisher<wit_imu_msgs::msg::Imu>("/imu",10);
    // 对发送变量处理
    send_data.resize(SEND_DATA_L,0);
    send_data[0] = SEND_HEAD;
    send_data[SEND_DATA_L-1] = SEND_END;
    // 接收变量处理：
    recv_buffer.reserve(128);
    _timer = this->create_wall_timer(std::chrono::milliseconds(10),std::bind(&BaseContrl::timer_callback, this));
    RCLCPP_INFO(this->get_logger(),"----------底盘节点启动----------");
}

void BaseContrl::timer_callback(){
    int len = this->_myserial->GetReadBufferUsedLen();
    if (len <= 0) {
        return;
    }
    std::vector<uint8_t> temp(len);
    int read_len = this->_myserial->SerialReciveData(temp.data(), len);
    if (read_len <= 0) {
        return;
    }
    recv_buffer.insert(recv_buffer.end(), temp.begin(), temp.begin() + read_len);
    while (recv_buffer.size() >= RECV_DATA_L) {
        auto head_it = std::find(recv_buffer.begin(), recv_buffer.end(), SEND_HEAD);

        if (head_it == recv_buffer.end()) {
            recv_buffer.clear();
            return;
        }

        recv_buffer.erase(recv_buffer.begin(), head_it);

        if (recv_buffer.size() < RECV_DATA_L) {
            return;
        }

        if (recv_buffer[RECV_DATA_L - 1] != SEND_END) {
            recv_buffer.erase(recv_buffer.begin());
            continue;
        }

        std::vector<uint8_t> frame(
            recv_buffer.begin(),
            recv_buffer.begin() + RECV_DATA_L
        );

        wit_imu_msgs::msg::Imu msg;
        // 到这里就是一帧完整的 34 字节数据
        int accx = ((int)frame.data()[1])<<24 | ((int)frame.data()[2])<<16 | ((int)frame.data()[3])<<8 | frame.data()[4];
        int accy = ((int)frame.data()[5])<<24 | ((int)frame.data()[6])<<16 | ((int)frame.data()[7])<<8 | frame.data()[8];
        int accz = ((int)frame.data()[9])<<24 | ((int)frame.data()[10])<<16 | ((int)frame.data()[11])<<8 | frame.data()[12];
        int roll = ((int)frame.data()[13])<<24 | ((int)frame.data()[14])<<16 | ((int)frame.data()[15])<<8 | frame.data()[16];
        int pitch = ((int)frame.data()[17])<<24 | ((int)frame.data()[18])<<16 | ((int)frame.data()[19])<<8 | frame.data()[20];
        int yaw = ((int)frame.data()[21])<<24 | ((int)frame.data()[22])<<16 | ((int)frame.data()[23])<<8 | frame.data()[24];
        int left_w = ((int)frame.data()[25])<<24 | ((int)frame.data()[26])<<16 | ((int)frame.data()[27])<<8 | frame.data()[28];
        int right_w = ((int)frame.data()[29])<<24 | ((int)frame.data()[30])<<16 | ((int)frame.data()[31])<<8 | frame.data()[32];
        memcpy(&_imu._acc_x,&accx,4);
        memcpy(&_imu._acc_y,&accy,4);
        memcpy(&_imu._acc_z,&accz,4);

        memcpy(&_imu.roll,&roll,4);
        memcpy(&_imu.pitch,&pitch,4);
        memcpy(&_imu.yaw,&yaw,4);

        memcpy(&_imu._left_wheel_vel,&left_w,4);
        memcpy(&_imu._right_wheel_vel,&right_w,4);

        msg.header.stamp = this->now();
        msg.header.frame_id = IMU_FRAME;
        msg.linear_acceleration.x = _imu._acc_x;
        msg.linear_acceleration.y = _imu._acc_y;
        msg.linear_acceleration.z = _imu._acc_z;

        msg.angle[0] = _imu.roll;
        msg.angle[1] = _imu.pitch;
        msg.angle[2] = _imu.yaw;

        msg.wheel_velocity[0] = _imu._left_wheel_vel;
        msg.wheel_velocity[1] = _imu._right_wheel_vel;

        imu_pub_->publish(msg);

        // std::cout<<"_acc_x: "<<_imu._acc_x<<std::endl;
        // std::cout<<"_acc_y: "<<_imu._acc_y<<std::endl;
        // std::cout<<"_acc_z: "<<_imu._acc_z<<std::endl;
        // std::cout<<"gyrox: "<<_imu._gyro_x<<std::endl;
        // std::cout<<"gyroy: "<<_imu._gyro_y<<std::endl;
        // std::cout<<"gyroz: "<<_imu._gyro_z<<std::endl;
        // std::cout<<"left_w: "<<_imu._left_wheel_vel<<std::endl;
        // std::cout<<"right_w: "<<_imu._right_wheel_vel<<std::endl;
        recv_buffer.erase(
            recv_buffer.begin(),
            recv_buffer.begin() + RECV_DATA_L
        );
    }
}

void BaseContrl::Control(const geometry_msgs::msg::Twist::SharedPtr msg)
{   
    float left_w = (msg->linear.x - (Wheel_Distance/2.0 * msg->angular.z)) / Wheel_Raduis;
    float right_w = (msg->linear.x + (Wheel_Distance/2.0 * msg->angular.z)) / Wheel_Raduis; 
    uint32_t left_raw  = 0;
    uint32_t right_raw = 0;

    // 获取 float 的 IEEE-754 原始二进制数据
    std::memcpy(&left_raw, &left_w, sizeof(float));
    std::memcpy(&right_raw, &right_w, sizeof(float));


    send_data[3] = static_cast<uint8_t>((left_raw >> 24) & 0xFF);
    send_data[4] = static_cast<uint8_t>((left_raw >> 16) & 0xFF);
    send_data[5] = static_cast<uint8_t>((left_raw >> 8)  & 0xFF);
    send_data[6] = static_cast<uint8_t>( left_raw        & 0xFF);
    
    send_data[7]  = static_cast<uint8_t>((right_raw >> 24) & 0xFF);
    send_data[8]  = static_cast<uint8_t>((right_raw >> 16) & 0xFF);
    send_data[9]  = static_cast<uint8_t>((right_raw >> 8)  & 0xFF);
    send_data[10] = static_cast<uint8_t>( right_raw        & 0xFF);
    send_data[11] = stretch;
    send_data[12] = this->_myserial->Check_Sum(SEND_DATA_L-2, send_data.data(), 1); // 计算校验和
#if IF_DEBUG
    // cout<<"send_data:\n"<<send_data.data()<<endl;
    RCLCPP_INFO(
        this->get_logger(),
        "linear_x: %.3f, angular_z: %.3f | "
        "send_data: "
        "%02X %02X %02X %02X %02X %02X %02X "
        "%02X %02X %02X %02X %02X %02X  %02X",
        left_w,
        right_w,
        static_cast<unsigned int>(send_data[0]),
        static_cast<unsigned int>(send_data[1]),
        static_cast<unsigned int>(send_data[2]),
        static_cast<unsigned int>(send_data[3]),
        static_cast<unsigned int>(send_data[4]),
        static_cast<unsigned int>(send_data[5]),
        static_cast<unsigned int>(send_data[6]),
        static_cast<unsigned int>(send_data[7]),
        static_cast<unsigned int>(send_data[8]),
        static_cast<unsigned int>(send_data[9]),
        static_cast<unsigned int>(send_data[10]),
        static_cast<unsigned int>(send_data[11]),
        static_cast<unsigned int>(send_data[12]),
        static_cast<unsigned int>(send_data[13])

    );

#endif
    this->_myserial->SendData(send_data.data(), send_data.size());
}

void BaseContrl::Stretch(const std_msgs::msg::UInt8::SharedPtr msg){
    // send_data[11] = msg->data;
    stretch = msg->data;
}

BaseContrl::~BaseContrl(){
    _myserial->~MySerial();
    delete  _myserial;
}


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    shared_ptr<BaseContrl> _base_contrl = make_shared<BaseContrl>();
    rclcpp::spin(_base_contrl);
    rclcpp::shutdown();
    return 0;
}