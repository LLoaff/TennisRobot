// Copyright 2021 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <limits>
#include <vector>
#include <cmath>

#include <opencv2/opencv.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include <sensor_msgs/msg/laser_scan.hpp>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2_ros/transform_broadcaster.h"
#include "wit_imu_msgs/msg/imu.hpp"

#include "rosgraph_msgs/msg/clock.hpp"
#include "builtin_interfaces/msg/time.hpp"

#include "control.h"
using namespace std;
// MuJoCo data structures
mjModel* m = NULL;                  // MuJoCo model
mjData* d = NULL;                   // MuJoCo data
mjvCamera cam;                      // abstract camera
mjvOption opt;                      // visualization options
mjvScene scn;                       // abstract scene
mjrContext con;                     // custom GPU context
mjvPerturb pert;

#define COLOR_TOPIC "/ascamera_hp60c/camera_publisher/rgb0/image"
#define DEPTH_TOPIC "/ascamera_hp60c/camera_publisher/depth0/image_raw"
#define DEPTH_VIS_TOPIC "/ascamera_hp60c/camera_publisher/depth0/image_vis"
// image_raw: 原始深度，单位米，适合算法/检测使用
// image_vis: 8-bit 可视化图，适合显示，不能直接用于精确深度计算
// 小车相机
mjvCamera cam2;
int width = 640;
int height = 480;

int imu_acc_id=-1;
int imu_gyro_id=-1;
int left_wheel_id=-1;
int right_wheel_id=-1;
int base_id=0;
#define ball_nums 11
int ball_geom_ids[ball_nums];
int ball_joint_ids[ball_nums];
// 模型位置
// 相机画面发布
rclcpp::Node::SharedPtr node;
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_pub;
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub;
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_vis_pub;
rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
rclcpp::Publisher<wit_imu_msgs::msg::Imu>::SharedPtr imu_pub;

std::unique_ptr<tf2_ros::TransformBroadcaster> tf_bro;

rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub;// 仿真时间发布

std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor;  // ros2 多线程执行器
std::shared_ptr<ControlNode> control_node;  // 控制节点指针
std::thread             spin_thread;

// mouse interaction
bool button_left = false;
bool button_middle = false;
bool button_right =  false;
double lastx = 0;
double lasty = 0;
std::vector<int> lidar_sensor_addresses;
// keyboard callback
void keyboard(GLFWwindow* window, int key, int scancode, int act, int mods) {
  // backspace: reset simulation
  if (act==GLFW_PRESS && key==GLFW_KEY_BACKSPACE) {
    mj_resetData(m, d);
    mj_forward(m, d);
  }
}

// mouse button callback
void mouse_button(GLFWwindow* window, int button, int act, int mods) {
  // update button state
  button_left = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS);
  button_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE)==GLFW_PRESS);
  button_right = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT)==GLFW_PRESS);

  // update mouse position
  glfwGetCursorPos(window, &lastx, &lasty);

  if (act == GLFW_RELEASE) {
        pert.active = 0;
        return;
    }

    // 按住 Ctrl，再按左键或右键时选择刚体
    bool ctrl_pressed =
        glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS ||
        glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;

    if (act == GLFW_PRESS && ctrl_pressed &&
        (button == GLFW_MOUSE_BUTTON_LEFT ||
         button == GLFW_MOUSE_BUTTON_RIGHT))
    {
        int win_width;
        int win_height;
        glfwGetWindowSize(window, &win_width, &win_height);

        mjtNum selected_point[3];
        int geom_id = -1;
        int flex_id = -1;
        int skin_id = -1;

        int body_id = mjv_select(
            m,
            d,
            &opt,
            static_cast<mjtNum>(win_width) / win_height,
            static_cast<mjtNum>(lastx) / win_width,
            1.0 - static_cast<mjtNum>(lasty) / win_height,
            &scn,
            selected_point,
            &geom_id,
            &flex_id,
            &skin_id
        );

        // body 0 是 world，不能被拖动
        if (body_id > 0) {
            pert.select = body_id;

            // 记录鼠标选中点在 body 局部坐标系中的位置
            mjtNum temp[3];
            mju_sub3(
                temp,
                selected_point,
                d->xpos + 3 * body_id
            );
            mju_mulMatTVec(
                pert.localpos,
                d->xmat + 9 * body_id,
                temp,
                3,
                3
            );

            mjv_initPerturb(m, d, &scn, &pert);

            if (button == GLFW_MOUSE_BUTTON_RIGHT) {
                pert.active = mjPERT_TRANSLATE;  // 施加拉力
            } else {
                pert.active = mjPERT_ROTATE;     // 施加扭矩
            }

            const char* body_name =
                mj_id2name(m, mjOBJ_BODY, body_id);
        } else {
            pert.select = 0;
            pert.active = 0;
        }
    }
}


// mouse move callback
void mouse_move(GLFWwindow* window, double xpos, double ypos) {
  // no buttons down: nothing to do
  if (!button_left && !button_middle && !button_right) {
    return;
  }

  // compute mouse displacement, save
  double dx = xpos - lastx;
  double dy = ypos - lasty;
  lastx = xpos;
  lasty = ypos;

  // get current window size
  int width, height;
  glfwGetWindowSize(window, &width, &height);

  // get shift key state
  bool mod_shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT)==GLFW_PRESS ||
                    glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT)==GLFW_PRESS);

  // determine action based on mouse button
  mjtMouse action;
  if (button_right) {
    action = mod_shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  } else if (button_left) {
    action = mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  } else {
    action = mjMOUSE_ZOOM;
  }

  // move camera
  // mjv_moveCamera(m, action, dx/height, dy/height, &scn, &cam);
  if (pert.active) {
    // Ctrl 拖动刚体
    mjv_movePerturb(
        m,
        d,
        action,
        dx / height,
        dy / height,
        &scn,
        &pert
    );
} else {
    // 普通拖动仍然操作相机
    mjv_moveCamera(
        m,
        action,
        dx / height,
        dy / height,
        &scn,
        &cam
    );
}
}


// scroll callback
void scroll(GLFWwindow* window, double xoffset, double yoffset) {
  // emulate vertical mouse motion = 5% of window height
  mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05*yoffset, &scn, &cam);
}

void SensorDataTest(){
  int id = mj_name2id(m,mjOBJ_SENSOR,"fr_thigh_joint_p");
  if(id == -1){
    cout<<"没有 找到这个sensor"<<endl;
  }
  int data_pos = m->sensor_adr[id];
  vector<float> sd (m->sensor_dim[id]);
  for(int i=0;i<sd.size();i++){
    cout<<"i: "<< i <<" "<< d->sensordata[data_pos+i]<<endl;
  }
}

void CameraInit(){

  int camid = mj_name2id(m,mjOBJ_CAMERA,"car_front_cam");
  if(camid == -1){
    cout<<"没有 找到这个camera"<<endl;
  }
  else{
    const double * campos = &m->cam_pos[camid * 3];
    mjv_defaultCamera(&cam2);
    cam2.fixedcamid = camid;
    cam2.type = mjCAMERA_FIXED;
  }
}

void ROS2Init(){
  node = rclcpp::Node::make_shared("mujoco_simulate_node");
  rgb_pub = node->create_publisher<sensor_msgs::msg::Image>(
        COLOR_TOPIC, 10);
  depth_pub = node->create_publisher<sensor_msgs::msg::Image>(
        DEPTH_TOPIC, 10);
  depth_vis_pub = node->create_publisher<sensor_msgs::msg::Image>(
        DEPTH_VIS_TOPIC, 10);
  imu_pub = node->create_publisher<wit_imu_msgs::msg::Imu>("/imu", 10);

  scan_pub = node->create_publisher<sensor_msgs::msg::LaserScan>(
    "/scan",
    50);
  clock_pub = node->create_publisher<rosgraph_msgs::msg::Clock>(
    "/clock",
    rclcpp::ClockQoS()
  );

  // 第二线程开启
  control_node = std::make_shared<ControlNode>(m,d,"/cmd_vel");
  executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor->add_node(control_node);
  spin_thread = std::thread([](){
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(0, &cpuset);
        CPU_SET(1, &cpuset);
        CPU_SET(2, &cpuset);
        pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
        executor->spin(); // 子线程在这里阻塞
    });
}

void CameraRun(builtin_interfaces::msg::Time sim_time){
    // 切换到离屏缓冲区
    mjr_setBuffer(mjFB_OFFSCREEN, &con);

    mjrRect viewport2 = {0, 0, width, height};
    
    mjv_updateScene(
      m,
      d,
      &opt,
      &pert,
      &cam2,
      mjCAT_ALL,
      &scn
    );
    mjr_render(viewport2, &scn, &con);

    std::vector<unsigned char> rgb_buffer(
          width * height * 3
    );

    std::vector<float> depth_buffer(
          width * height
    );

    mjr_readPixels(rgb_buffer.data(), depth_buffer.data(), viewport2, &con);

    cv::Mat rgb_image(
          height,
          width,
          CV_8UC3,
          rgb_buffer.data()
      );
    cv::flip(
        rgb_image,
        rgb_image,
        0
    );
    // 创建浮点类型的深度图像，并翻转成与 RGB 图像一致的方向
    cv::Mat depth_raw(
          height,
          width,
          CV_32FC1,
          depth_buffer.data()
      );

    cv::flip(depth_raw, depth_raw, 0);

    // // 定义深度范围（0-3米）
    // const float min_depth_m = 0.0f; // 最小深度（0米）
    // const float max_depth_m = 3.0f; // 最大深度（3米）
    // 假设相机参数（根据你的实际设置调整）
    const float near_clip = static_cast<float>(m->vis.map.znear * m->stat.extent); // 近裁剪面（米）
    const float far_clip = static_cast<float>(m->vis.map.zfar * m->stat.extent); // 远裁剪面（米）
    if (
        !std::isfinite(near_clip) ||
        !std::isfinite(far_clip) ||
        near_clip <= 0.0f ||
        far_clip <= near_clip
    )
    {
        std::cerr
            << "非法裁剪距离,near="
            << near_clip
            << ", far="
            << far_clip
            << std::endl;

        mjr_setBuffer(mjFB_WINDOW, &con);
        return;
    }

    cv::Mat linear_depth_m;
    cv::Mat denominator;

    if (con.readDepthMap == mjDEPTH_ZERONEAR)
    {
        // depth_raw:
        // 0 -> near
        // 1 -> far
        denominator =
            far_clip
            - depth_raw * (far_clip - near_clip);

        cv::divide(
            near_clip * far_clip,
            denominator,
            linear_depth_m
        );

        // 没有物体的远平面像素设为NaN
        linear_depth_m.setTo(
            std::numeric_limits<float>::quiet_NaN(),
            depth_raw >= 0.999999f
        );
    }

    else
    {
        // reversed Z:
        // 1 -> near
        // 0 -> far
        denominator =
            near_clip
            + depth_raw * (far_clip - near_clip);

        cv::divide(
            near_clip * far_clip,
            denominator,
            linear_depth_m
        );

        linear_depth_m.setTo(
            std::numeric_limits<float>::quiet_NaN(),
            depth_raw <= 0.000001f
        );
    }


    // 话题消息装填
    auto rgb_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "rgb8", rgb_image).toImageMsg();
    rgb_msg->header.stamp = sim_time;
    rgb_msg->header.frame_id = "camera_link";

    auto depth_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "32FC1", linear_depth_m).toImageMsg();
    depth_msg->header.stamp = sim_time;
    depth_msg->header.frame_id = "camera_link";

    rgb_pub->publish(*rgb_msg); // 彩色图像话题发布
    depth_pub->publish(*depth_msg); // 原始深度米值，适合算法/检测

    cv::waitKey(1);
    // 释放内存
    mjr_setBuffer(mjFB_WINDOW, &con);
}

void ImuInit(){
  imu_acc_id = mj_name2id(m,mjOBJ_SENSOR,"imu_acc");
  imu_gyro_id = mj_name2id(m,mjOBJ_SENSOR,"imu_gyro");
  left_wheel_id = mj_name2id(m,mjOBJ_SENSOR,"left_wheel_vel");
  right_wheel_id = mj_name2id(m,mjOBJ_SENSOR,"right_wheel_vel");
  if(imu_acc_id == -1){
    cout<<"没有 找到imu_acc "<<endl;
  }
  if(imu_gyro_id == -1){
    cout<<"没有 找到imu_gyro"<<endl;
  }
  if(left_wheel_id == -1){
    cout<<"没有 找到left_wheel_vel"<<endl;
  }
  if(right_wheel_id == -1){
    cout<<"没有 找到right_wheel_vel"<<endl;
  }
;
}

void PosInit(){
  base_id = mj_name2id(m,mjOBJ_BODY,"root");
  if(base_id == -1){
    cout<<"没有 root"<<endl;
  }
  // 网球id初始化：
  ball_geom_ids[0] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_1_geom");
  ball_geom_ids[1] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_2_geom");
  ball_geom_ids[2] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_3_geom");
  ball_geom_ids[3] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_4_geom");
  ball_geom_ids[4] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_5_geom");
  ball_geom_ids[5] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_6_geom");
  ball_geom_ids[6] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_7_geom");
  ball_geom_ids[7] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_8_geom");
  ball_geom_ids[8] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_9_geom");
  ball_geom_ids[9] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_10_geom");
  ball_geom_ids[10] = mj_name2id(m, mjOBJ_GEOM, "tennis_ball_11_geom");

  ball_joint_ids[0] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_1_joint");
  ball_joint_ids[1] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_2_joint");
  ball_joint_ids[2] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_3_joint");
  ball_joint_ids[3] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_4_joint");
  ball_joint_ids[4] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_5_joint");
  ball_joint_ids[5] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_6_joint");
  ball_joint_ids[6] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_7_joint");
  ball_joint_ids[7] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_8_joint");
  ball_joint_ids[8] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_9_joint");
  ball_joint_ids[9] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_10_joint");
  ball_joint_ids[10] = mj_name2id(m, mjOBJ_JOINT, "tennis_ball_11_joint");

  // cout << "ball3_geom_id = " << ball3_geom_id << endl;
  // cout << "ball3_joint_id = " << ball3_joint_id << endl;

  odom_pub = node->create_publisher<nav_msgs::msg::Odometry>(
        "/odom", 10);
  tf_bro = std::make_unique<tf2_ros::TransformBroadcaster>(node);
}

// 检测网球是否接触到小车
void CheckBallContact(){
  for(int i=0;i<d->ncon;i++){
    mjContact* contact = d->contact+i;
    int ge1 = contact->geom1;
    int ge2 = contact->geom2;

    // 判断下碰撞的物体力有没有网球
    int ball_index = -1;

    for (int k = 0; k < ball_nums; k++) {
        if (ge1 == ball_geom_ids[k] || ge2 == ball_geom_ids[k]) {
            ball_index = k;
            break;
        }
    }

    if (ball_index < 0) {
        continue;
    }
    int other_geom = (ge1 == ball_geom_ids[ball_index]) ? ge2 : ge1;
    int other_body = m->geom_bodyid[other_geom];

    bool hit_car = false;
    while (other_body != 0) {
      if (other_body == base_id) {
        hit_car = true;
        break;
      }
      other_body = m->body_parentid[other_body];
    }

    if (!hit_car) {
      continue;
    }

    int qpos_adr = m->jnt_qposadr[ball_joint_ids[ball_index]];
    int qvel_adr = m->jnt_dofadr[ball_joint_ids[ball_index]];

    // 瞬移到新位置
    float new_x = rand() % 15;
    float new_y = rand() % 8;
    d->qpos[qpos_adr + 0] = new_x;
    d->qpos[qpos_adr + 1] = new_y;
    d->qpos[qpos_adr + 2] = 2.0;

    // 姿态清零，四元数设为单位姿态
    d->qpos[qpos_adr + 3] = 1.0;
    d->qpos[qpos_adr + 4] = 0.0;
    d->qpos[qpos_adr + 5] = 0.0;
    d->qpos[qpos_adr + 6] = 0.0;

    // 速度清零，不然传送后可能继续飞
    for (int j = 0; j < 6; j++) {
        d->qvel[qvel_adr + j] = 0.0;
    }

    mj_forward(m, d);
    break;
    
  }
}

void PosRun(builtin_interfaces::msg::Time sim_time){
  nav_msgs::msg::Odometry odom_msg;

  odom_msg.header.stamp = sim_time;
  odom_msg.header.frame_id = "odom";
  odom_msg.child_frame_id = "base_link";

  odom_msg.pose.pose.position.x = d->xpos[base_id * 3 + 0];
  odom_msg.pose.pose.position.y = d->xpos[base_id * 3 + 1];
  odom_msg.pose.pose.position.z = d->xpos[base_id * 3 + 2];

  odom_msg.pose.pose.orientation.x = d->xquat[base_id * 4 + 1];
  odom_msg.pose.pose.orientation.y = d->xquat[base_id * 4 + 2];
  odom_msg.pose.pose.orientation.z = d->xquat[base_id * 4 + 3];
  odom_msg.pose.pose.orientation.w = d->xquat[base_id * 4 + 0];

  odom_msg.twist.twist.angular.x = d->cvel[base_id * 6 + 0];
  odom_msg.twist.twist.angular.y = d->cvel[base_id * 6 + 1];
  odom_msg.twist.twist.angular.z = d->cvel[base_id * 6 + 2];
  
  odom_msg.twist.twist.linear.x = d->cvel[base_id * 6 + 3];
  odom_msg.twist.twist.linear.y = d->cvel[base_id * 6 + 4];
  odom_msg.twist.twist.linear.z = d->cvel[base_id * 6 + 5];

  // tf变换数据处理
  geometry_msgs::msg::TransformStamped tfs;
  tfs.header.stamp = sim_time;
  tfs.header.frame_id = "odom";
  tfs.child_frame_id = "base_link";
  tfs.transform.translation.x = odom_msg.pose.pose.position.x;
  tfs.transform.translation.y = odom_msg.pose.pose.position.y;
  tfs.transform.translation.z = odom_msg.pose.pose.position.z;
  tfs.transform.rotation.x = odom_msg.pose.pose.orientation.x;
  tfs.transform.rotation.y = odom_msg.pose.pose.orientation.y;
  tfs.transform.rotation.z = odom_msg.pose.pose.orientation.z;
  tfs.transform.rotation.w = odom_msg.pose.pose.orientation.w;

  tf_bro->sendTransform(tfs);
  odom_pub->publish(odom_msg);
}

bool LidarSensorsinit(const mjModel* m)
{
    constexpr int ray_count = 360;

    lidar_sensor_addresses.clear();
    lidar_sensor_addresses.reserve(ray_count);

    for (int i = 0; i < ray_count; ++i) {
        char sensor_name[64];

        std::snprintf(
            sensor_name,
            sizeof(sensor_name),
            "lidar%03d",
            i
        );

        int sensor_id = mj_name2id(
            m,
            mjOBJ_SENSOR,
            sensor_name
        );

        if (sensor_id < 0) {
            std::cerr << "Cannot find sensor: "
                      << sensor_name << std::endl;
            return false;
        }

        if (m->sensor_dim[sensor_id] != 1) {
            std::cerr << "Invalid sensor dimension: "
                      << sensor_name << std::endl;
            return false;
        }

        lidar_sensor_addresses.push_back(
            m->sensor_adr[sensor_id]
        );
    }

    return true;
}

void LidarScanRun(builtin_interfaces::msg::Time sim_time)
{
    sensor_msgs::msg::LaserScan scan_msg;

    scan_msg.header.stamp = sim_time;
    scan_msg.header.frame_id = "lidar_link";

    constexpr int ray_count = 360;
    constexpr float range_min = 0.02f;
    constexpr float range_max = 10.0f;

    scan_msg.angle_min = 0.0f;
    scan_msg.angle_max =
        static_cast<float>(2.0 * M_PI - 2.0 * M_PI / ray_count);

    scan_msg.angle_increment =
        static_cast<float>(2.0 * M_PI / ray_count);

    scan_msg.range_min = range_min;
    scan_msg.range_max = range_max;

    scan_msg.ranges.resize(ray_count);

    for (int i = 0; i < ray_count; ++i) {
        double distance =
            d->sensordata[lidar_sensor_addresses[i]];

        if (distance < 0.0 || distance > range_max) {
            scan_msg.ranges[i] =
                std::numeric_limits<float>::infinity();
        } else {
            scan_msg.ranges[i] =
                std::max(
                    range_min,
                    static_cast<float>(distance)
                );
        }
    }

    scan_pub->publish(scan_msg);
}

void ImuUpdate(builtin_interfaces::msg::Time sim_time){
  wit_imu_msgs::msg::Imu imu_msg;

  double acc_x = d->sensordata[m->sensor_adr[imu_acc_id] + 0];
  double acc_y = d->sensordata[m->sensor_adr[imu_acc_id] + 1];
  double acc_z = d->sensordata[m->sensor_adr[imu_acc_id] + 2];

  double gyro_x = d->sensordata[m->sensor_adr[imu_gyro_id] + 0];
  double gyro_y = d->sensordata[m->sensor_adr[imu_gyro_id] + 1];
  double gyro_z = d->sensordata[m->sensor_adr[imu_gyro_id] + 2];

  double left_wheel_vel = d->sensordata[m->sensor_adr[left_wheel_id]];
  double right_wheel_vel = d->sensordata[m->sensor_adr[right_wheel_id]];

  imu_msg.header.stamp = sim_time;
  imu_msg.header.frame_id = "imu_link";
  imu_msg.linear_acceleration.x = acc_x;
  imu_msg.linear_acceleration.y = acc_y;
  imu_msg.linear_acceleration.z = acc_z;

  imu_msg.angular_velocity.x = gyro_x;
  imu_msg.angular_velocity.y = gyro_y;
  imu_msg.angular_velocity.z = gyro_z;

  imu_msg.wheel_velocity[0] = left_wheel_vel;
  imu_msg.wheel_velocity[1] = right_wheel_vel;

  imu_pub->publish(imu_msg);
}

// 仿真时间获取
builtin_interfaces::msg::Time GetSimTime()
{
  builtin_interfaces::msg::Time sim_time;
  sim_time.sec = (int32_t)std::floor(d->time);
  sim_time.nanosec = (uint32_t)((d->time - sim_time.sec) * 1e9);
  return sim_time;
}
// main function
int main(int argc, const char** argv) {

  // load and compile model
  char error[1000] = "Could not load binary model";
  const std::string model_path =
      ament_index_cpp::get_package_share_directory("mujoco_simulate") +
      "/model/tenniscar.xml";
  m = mj_loadXML(model_path.c_str(), 0, error, 1000);
  
  if (!m) {
    mju_error("Load model error: %s", error);
  }

  // make data
  d = mj_makeData(m);

  // init GLFW
  if (!glfwInit()) {
    mju_error("Could not initialize GLFW");
  }

  // create window, make OpenGL context current, request v-sync
  GLFWwindow* window = glfwCreateWindow(1200, 900, "Demo", NULL, NULL);
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  //  

  // initialize visualization data structures
  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultScene(&scn);
  mjr_defaultContext(&con);
  mjv_defaultPerturb(&pert);
  
  opt.flags[mjVIS_PERTFORCE] = 1;
  opt.flags[mjVIS_PERTOBJ] = 1;
  opt.flags[mjVIS_RANGEFINDER] = 0;
  
  // create scene and context
  mjv_makeScene(m, &scn, 2000);
  mjr_makeContext(m, &con, mjFONTSCALE_150);
  mjr_resizeOffscreen(
    width,
    height,
    &con
  );
  con.readDepthMap = mjDEPTH_ZERONEAR;////////
 

  // install GLFW mouse and keyboard callbacks
  glfwSetKeyCallback(window, keyboard);
  glfwSetCursorPosCallback(window, mouse_move);
  glfwSetMouseButtonCallback(window, mouse_button);
  glfwSetScrollCallback(window, scroll);
  
  // ROS2 初始化
  rclcpp::init(argc, argv);
  ROS2Init();
  ImuInit();
  PosInit();
  LidarSensorsinit(m);
  //相机初始化
  CameraInit();
  // run main loop, target real-time simulation and 60 fps rendering
  while (rclcpp::ok() && !glfwWindowShouldClose(window)) {
    mjtNum simstart = d->time;
    while (d->time - simstart < 1.0/90.0) {
      // 清除上一仿真步残留的外力
      mju_zero(d->xfrc_applied, 6 * m->nbody);

      // 将鼠标产生的扰动力写入 xfrc_applied
      mjv_applyPerturbForce(m, d, &pert);
      mj_step(m, d);
      CheckBallContact();
    }

    // 仿真时间发布：
    builtin_interfaces::msg::Time sim_time = GetSimTime();
    rosgraph_msgs::msg::Clock clock_msg;
    clock_msg.clock = sim_time;
    clock_pub->publish(clock_msg);
    ImuUpdate(sim_time);
    CameraRun(sim_time);
    PosRun(sim_time);
    LidarScanRun(sim_time);
    // get framebuffer viewport
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

    // update scene and render
    mjv_updateScene(m, d, &opt, &pert, &cam, mjCAT_ALL, &scn);
    mjr_render(viewport, &scn, &con);

    // swap OpenGL buffers (blocking call due to v-sync)
    glfwSwapBuffers(window);

    // process pending GUI events, call GLFW callbacks
    glfwPollEvents();
  }

  //free visualization storage
  mjv_freeScene(&scn);
  mjr_freeContext(&con);

  // free MuJoCo model and data
  mj_deleteData(d);
  mj_deleteModel(m);
  if (executor){
    executor->cancel();
  }

  if (spin_thread.joinable()){
    spin_thread.join();
  }
  // terminate GLFW (crashes with Linux NVidia drivers)
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
