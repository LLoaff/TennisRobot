# TennisRobot
<img src="https://cdn.nlark.com/yuque/0/2026/jpeg/70181844/1787803066333-9d70c9c0-532b-4d7e-a7ab-0b8c6aafe3b8.jpeg" width="3072" title="" crop="0,0,1,1" id="ub1d77e20" class="ne-image">

# 纯视觉寻球演示：
[https://github.com/user-attachments/assets/e82b0e4a-18d1-4a08-a6e1-f68eec36a5bb](https://github.com/user-attachments/assets/e82b0e4a-18d1-4a08-a6e1-f68eec36a5bb)



# 导航寻球演示

https://github.com/user-attachments/assets/f3c52a7a-5bfd-454f-aa0b-cc4489d0782d

https://github.com/user-attachments/assets/34b452d1-102b-433a-a516-693cfd9b5746


# 网球拾取机器人 ROS2 算法包说明
本文档面向具备 ROS2 基础的客户或集成工程师，说明 `TennisRobot-Algorithm` 工作区中与实机算法相关的 ROS2 包、启动入口、主要话题和常用配置位置。

## 1. 核心算法链路
```latex
深度相机 / 激光雷达 / 底盘 MCU
-> ROS2 驱动与消息桥接
-> 网球检测、里程计
-> 状态机决策
-> /cmd_vel 与 stretch 控制输出
-> 底盘与收球机构
```



## 2. 包结构总览
| 包路径 | 类型 | 主要作用 |
| --- | --- | --- |
| `src/turn_on_wit_robot` | C++ | 底盘 MCU 串口桥接，订阅 `/cmd_vel` 和 `stretch`，发布 `/imu`，并提供一键启动入口 |
| `src/ball_detect` | Python | 网球检测节点，订阅相机 RGB/Depth 图像，发布网球检测结果和调试图 |
| `src/control_pkg` | C++ | 拾球状态机，订阅检测和里程计，发布速度命令与收球机构挡位 |
| `src/odom_pub` | C++ | 根据底盘回传的 IMU 与轮速估计 `/odom`，并发布 `odom -> base_link` TF |
| `src/jie_ware_ros2` | C++/Launch | 激光定位、地图加载、Nav2 bringup 和 RViz 配置，当前作为导航开发中功能包提供 |
| `src/local_planner_wit` | C++ | WIT 自研 Nav2 局部规划器插件 `wit_planner::WitPlanner`，在简单导航场景中路径跟随效果更直接，当前作为导航开发中功能包提供 |
| `src/map_make` | Launch/Config | Cartographer 与 slam_toolbox 建图启动配置，当前作为建图开发中功能包提供 |
| `src/tennisCar_description` | URDF | 机器人模型、mesh、TF tree 与 RViz 配置 |
| `src/depend/ascamera` | C++ | 安思疆深度相机 ROS2 驱动 |
| `src/depend/ldlidar_ros2` | C++ | LD 系列激光雷达 ROS2 驱动 |
| `src/depend/wit_imu_msgs` | Interface | 自定义 `wit_imu_msgs/msg/Imu` 消息 |


## 3. 推荐启动方式
### 3.1 编译
在已安装 ROS2、Nav2 和相关硬件依赖的环境中：

```bash
cd TennisRobot-Algorithm
source /opt/ros/<ros-distro>/setup.bash
```

优先编译depend文件夹下的包，这些包分别是ascamera 、ldlidar_ros2、wit_imu_msgs，分别是摄像头、雷达的依赖，wit的底层消息类型包

```bash
colcon build --packages-select ascamera
colcon build --packages-select ldlidar_ros2
colcon build --packages-select wit_imu_msgs
编译完一定要：
source install/setup.bash  
不然后续编译会报错，然后继续编译功能包：
网球检测功能：
colcon build --packages-select ball_detect
里程计计算、发布功能：
colcon build --packages-select odom_pub
底层消息接收、发送功能：
colcon build --packages-select turn_on_wit_robot
导航功能包：
colcon build --packages-select jie_ware_ros2
辅助导航的局部规划器包：
colcon build --packages-select local_planner_wit
建图包：
colcon build --packages-select map_make
核心算法控制包：
colcon build --packages-select control_pkg
```

### 3.2 核心算法启动流程
当前核心算法有两种： 1、导航寻球算法     2、纯视觉寻球(无法解决穿网问题)

在control_pkg包中的src/communicate.cpp 的构造函数中，修改此处的Detect_mode参数可切换算法

<img src="https://cdn.nlark.com/yuque/0/2026/png/70181844/1787801459729-82c31753-1b20-4072-8c13-6b267285cb15.png" width="297.2727208295146" title="" crop="0,0,1,1" id="uaf3e7fa6" class="ne-image">

<img src="https://cdn.nlark.com/yuque/0/2026/png/70181844/1787801352426-3d9df77b-86e4-4a9c-8536-99e64f49ad45.png" width="1102.7272488263034" title="" crop="0,0,1,1" id="u96b5cdf1" class="ne-image">

注意：如果使用导航寻球算法，需要提前准备map地图

运行示例：

1、启动底层：

ros2 launch turn_on_wit_robot turn_on_wit_robot.launch.py

2、启动建图包：

ros2 launch map_make slamtoolbox.launch.py

3、启动ros2自带的键盘控制：

ros2 run teleop_twist_keyboard teleop_twist_keyboard

4、保存地图：

ros2 run nav2_map_server map_saver_cli

5、把保存好的地图放在jie_ware_ros2文件夹下的map/

6、修改jie_ware_ros2的config配置文件lidar_loc_nav2_launch.yaml

<img src="https://cdn.nlark.com/yuque/0/2026/png/70181844/1787802070010-54bf488a-220f-498a-aba6-4d530458cfde.png" width="745.4545292972537" title="" crop="0,0,1,1" id="u8a9f6572" class="ne-image">

导航寻球算法 启动示例：

1：启动硬件驱动、机器人描述、底盘桥接和球检测：

```bash
ros2 launch turn_on_wit_robot turn_on_wit_robot.launch.py
```

2：启动导航包：

```bash
ros2 launch jie_ware_ros2 bringup.launch.py
```

3：启动拾球状态机控制节点：(Detect_mode 需改为DetectMode::NAV)

```bash
ros2 run control_pkg control
```

其中 `turn_on_wit_robot.launch.py` 当前会启动：

+ `tennisCar_description`：机器人 URDF 与可视化相关节点。
+ `turn_on_wit_robot`：底盘串口桥接节点 `base_node`
+ `wit_lidar.launch.py`：雷达驱动。
+ `wit_camera.launch.py`：深度相机驱动。
+ `ball_detect`：网球检测节点。

纯视觉寻球算法 启动示例：

1：启动硬件驱动、机器人描述、底盘桥接和球检测：

```bash
ros2 launch turn_on_wit_robot turn_on_wit_robot.launch.py
```

2：启动拾球状态机控制节点：(Detect_mode 需改为DetectMode::DETECT)

```bash
ros2 run control_pkg control
```

### 3.3 各包 launch 说明
| 包 | launch 文件 | 用途 | 当前状态 |
| --- | --- | --- | --- |
| `turn_on_wit_robot` | `turn_on_wit_robot.launch.py` | 核心实机启动入口，启动机器人描述、雷达、底盘桥接、相机和球检测 | 当前核心流程使用 |
| `turn_on_wit_robot` | `wit_camera.launch.py` | 启动安思疆深度相机节点 `ascamera_node`，提供 RGB/Depth 图像 | 当前核心流程使用 |
| `turn_on_wit_robot` | `wit_lidar.launch.py` | 根据 `wit_param.yaml` 的 `lidar_type` 启动对应雷达驱动 | 当前核心流程使用 |
| `tennisCar_description` | `description.launch.py` | 启动 `robot_state_publisher`、`joint_state_publisher` 和 RViz，发布机器人模型 TF | 当前核心流程使用 |
| `depend/ascamera` | `hp60c.launch.py` | 单独启动 HP60C 深度相机驱动 | 硬件单测/调试使用 |
| `depend/ldlidar_ros2` | `ld19.launch.py` | 单独启动 LD19 雷达驱动，并发布雷达静态 TF | 硬件单测/调试使用 |
| `depend/ldlidar_ros2` | `viewer_ld19.launch.py` | 启动 LD19 雷达并打开 RViz 查看 `/scan` | 调试工具 |
| `jie_ware_ros2` | `bringup.launch.py` | 启动地图、激光定位、Nav2 lifecycle 和 RViz | 导航开发中，仅提供功能包 |
| `local_planner_wit` | `bringup.launch.py` | 转调 `jie_ware_ros2/bringup.launch.py`，用于启动 Nav2 相关功能，并加载 WIT 自研局部规划器 | 导航开发中，仅提供功能包 |
| `map_make` | `cartographer_bringup.launch.py` | 启动 Cartographer 建图相关节点，同时拉起机器人描述、雷达、里程计和底盘桥接 | 建图开发中，仅提供功能包 |
| `map_make` | `slamtoolbox.launch.py` | 启动 slam_toolbox 建图相关节点，同时拉起机器人描述、雷达、里程计和底盘桥接 | 建图开发中，仅提供功能包 |


### 3.4 建图与导航说明
建图和导航当前处于开发中，相关包会随工程提供给客户，但不作为当前核心拾球算法的稳定启动链路。客户如需验证功能包，可参考以下命令进行独立调试。

Cartographer 建图：

```bash
ros2 launch map_make cartographer_bringup.launch.py
```

slam_toolbox 建图：

```bash
ros2 launch map_make slamtoolbox.launch.py
```

Nav2 导航：

```bash
ros2 launch local_planner_wit bringup.launch.py
```

`local_planner_wit` 中的 `wit_planner::WitPlanner` 是 WIT 自研局部规划器，用作 Nav2 Controller 插件。该规划器逻辑较轻量，主要面向简单场地中的到点和路径跟随任务，在障碍物、路径复杂度较低的导航功能中通常能获得更直接、稳定的控制效果。导航功能当前仍在开发中，客户可将该包作为后续 Nav2 集成和调参基础。

## 4. 运行链路
### 4.1 感知链路
```latex
ascamera_node
-> /ascamera_hp60c/camera_publisher/rgb0/image
-> /ascamera_hp60c/camera_publisher/depth0/image_raw
-> ball_detect
-> /tennis_ball/detections
```

`ball_detect` 使用 `model/best.pt` 做网球检测，类别名要求为 `tennis-ball`。检测结果使用 `vision_msgs/Detection3DArray` 发布，其中检测框中心像素和深度会写入 `bbox.center.position`。

### 4.2 底盘与里程计链路
```latex
/cmd_vel + stretch
-> turn_on_wit_robot::base_node
-> 底盘 MCU 串口控制帧

底盘 MCU 状态帧
-> turn_on_wit_robot::base_node
-> /imu
-> odom_pub::estimate
-> /odom + odom -> base_link
```

`turn_on_wit_robot` 负责把上层速度命令转换为左右轮目标角速度，并把 MCU 回传的 IMU、左右轮速封装成 `wit_imu_msgs/msg/Imu`。

### 4.3 决策与拾球链路
```latex
/tennis_ball/detections + /odom
-> control_pkg 状态机
-> /cmd_vel
-> stretch
```

状态机主要包含：

| 状态 | 作用 |
| --- | --- |
| `INSPECT` | 巡检/搜索目标，等待稳定检测 |
| `DETECT` | 根据检测像素、深度和车体位姿估算目标位置 |
| `NAV_TO` | 通过 Nav2 导航到目标附近 |
| `COLLECT` | 视觉闭环靠近并打开收球机构 |


当前核心拾球功能运行时，客户可观察到以下主要现象：

1. 未识别到网球时，机器人原地旋转，持续搜索视野内的网球目标。
2. 识别到网球后，检测节点持续发布目标位置，状态机控制底盘朝网球方向追踪靠近。
3. 靠近到拾球区域后，状态机打开收球机构并完成收球动作。
4. 完成一次收球后，机器人重新进入原地旋转搜索状态，继续寻找下一个网球。

## 5. 主要 ROS2 接口
| 接口 | 类型 | 发布者 | 订阅者 | 说明 |
| --- | --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `control_pkg` / 手动测试 | `turn_on_wit_robot` | 底盘速度命令 |
| `stretch` | `std_msgs/msg/UInt8` | `control_pkg` | `turn_on_wit_robot` | 收球机构挡位 |
| `/imu` | `wit_imu_msgs/msg/Imu` | `turn_on_wit_robot` | `odom_pub` | IMU 与左右轮速度 |
| `/odom` | `nav_msgs/msg/Odometry` | `odom_pub` | `control_pkg` / Nav2 功能包 | 机器人里程计 |
| `/tennis_ball/detections` | `vision_msgs/msg/Detection3DArray` | `ball_detect` | `control_pkg` | 网球检测结果 |
| `/tennis_ball/image` | `sensor_msgs/msg/Image` | `ball_detect` | RViz / rqt | 检测调试图 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 雷达驱动 | 定位 / Nav2 / 建图 | 激光数据 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 action server | `control_pkg` action client | 导航目标接口，开发中功能 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | RViz | `jie_ware_ros2` | 初始位姿 |


## 6. 常用配置入口
### 6.1 硬件配置
文件：`src/turn_on_wit_robot/config/wit_param.yaml`

常用字段：

```yaml
chassis_serial_port: /dev/wit_controller
lidar_type: ld19
x10:
  lidar_port: /dev/wit_lidar
camera_mode: astra_pro
```

客户现场更换串口、雷达或相机时，优先检查该文件和对应 launch 文件：

+ `src/turn_on_wit_robot/launch/wit_lidar.launch.py`
+ `src/turn_on_wit_robot/launch/wit_camera.launch.py`
+ `src/depend/ldlidar_ros2/launch/ld19.launch.py`

### 6.2 拾球控制参数
文件：`src/control_pkg/config/control_param.yaml`

主要参数：

| 参数 | 说明 |
| --- | --- |
| `Detect_mode` | 检测/导航策略模式，建议现场配置为明确整数 |
| `Inspection_times` | 巡检状态下累计检测次数阈值 |
| `Detection_times` | 导航模式下目标定位累计次数阈值 |
| `Nav_threshold` | Nav2 剩余距离小于该值后进入拾球 |
| `Detect_target_size` | 视觉闭环拾球时目标检测框面积 |
| `Detect_target_width` | 视觉闭环拾球时目标中心像素 x |
| `Camera_x/y/z` | 相机相对车体坐标偏移 |
| `Out_yaw_vel_max` | 拾球角速度限幅 |
| `Out_distance_vel_max` | 拾球线速度限幅 |
| `kp_yaw/kd_yaw` | 横向对准 PD 参数 |
| `kp_distance/kd_distance` | 前后靠近 PD 参数 |


### 6.3 检测模型配置
文件：

+ `src/ball_detect/ball_detect/detect.py`
+ `src/ball_detect/setup.py`
+ `src/ball_detect/model/best.pt`

关键默认值：

```python
COLOR_TOPIC = "/ascamera_hp60c/camera_publisher/rgb0/image"
DEPTH_TOPIC = "/ascamera_hp60c/camera_publisher/depth0/image_raw"
CONF = 0.7
CLASS_NAME = "tennis-ball"
```

如果客户替换模型，需要确认：

+ `best.pt` 文件存在并会被 `setup.py` 安装到 share 目录。
+ 模型类别名与 `CLASS_NAME` 一致。
+ 相机 topic 与现场实际 topic 一致。

### 6.4 地图与 Nav2 配置
入口文件：

+ `src/jie_ware_ros2/config/lidar_loc_nav2_launch.yaml`
+ `src/jie_ware_ros2/config/nav2_lidar_loc_params.yaml`
+ `src/jie_ware_ros2/maps/`

常用字段：

```yaml
map: maps/tennis_map3.yaml
use_sim_time: 'True'
base_frame: base_link
odom_frame: odom
laser_frame: lidar_link
laser_topic: scan
use_rviz: 'True'
```

建图和导航目前处于开发中，当前交付仅提供功能包和配置入口。实机部署或二次开发时应重点确认 `use_sim_time`。如果现场没有 `/clock`，应使用实时时钟配置，否则 Nav2、TF 或 lifecycle 节点可能表现为已启动但不正常推进。

## 7. 常见问题
建议按以下顺序验证，便于定位问题：

1. 硬件枚举：确认相机、雷达、底盘串口设备名存在。
2. 单驱动验证：分别确认相机图像、雷达 `/scan`、底盘 `/imu` 能正常发布。
3. 里程计验证：启动 `odom_pub`，确认 `/odom` 和 `odom -> base_link` TF 连续更新。
4. 检测验证：启动 `ball_detect`，确认 `/tennis_ball/detections` 和 `/tennis_ball/image` 有输出。
5. 手动底盘验证：发布 `/cmd_vel`，确认底盘运动方向和速度比例正确。
6. 状态机验证：启动 `control_pkg`，观察 `/cmd_vel`、`stretch` 和状态机输出。
7. 可选功能包验证：如需评估开发中的建图/导航功能，可单独启动 Nav2 或建图 launch，在 RViz 中确认地图、TF、规划和控制输出。
8. control_pkg 编译卡顿：  限制编译的线程：MAKEFLAGS="-j1 -l1" colcon build   
--packages-select 包名称   
--parallel-workers 1   
--event-handlers console_direct+
9. 运行底盘控制包后，小车接受cmd_vel不动： 1、复位一下小车上的stm32f103开发版  
                               2、雷达与底盘控制的串口映射错误，底盘控制映射应为 /dev/ttyUSB0,雷达为/dev/ttyUSB1

## 8. 常见适配点
| 适配目标 | 优先修改位置 |
| --- | --- |
| 改底盘串口设备名 | `turn_on_wit_robot/config/wit_param.yaml`、`turn_on_wit_robot/src/main.cpp` |
| 改底盘控制协议 | `turn_on_wit_robot/src/main.cpp`、`turn_on_wit_robot/src/serial.cpp` |
| 改轮径/轮距 | `turn_on_wit_robot/src/main.cpp`、`odom_pub/include/math_tool.h`、`control_pkg/config/control_param.yaml` |
| 改相机型号或 topic | `turn_on_wit_robot/launch/wit_camera.launch.py`、`ball_detect/detect.py` |
| 改雷达型号或端口 | `turn_on_wit_robot/config/wit_param.yaml`、`wit_lidar.launch.py` |
| 替换检测模型 | `ball_detect/model/best.pt`、`ball_detect/detect.py`、`ball_detect/setup.py` |
| 调整拾球速度和精度 | `control_pkg/config/control_param.yaml`、`control_pkg/src/FSM/Collect_state.cpp` |
| 修改状态机流程 | `control_pkg/src/FSM/*.cpp`、`control_pkg/include/FSM/FSM_Enum.h` |
| 更换地图 | `jie_ware_ros2/maps/`、`lidar_loc_nav2_launch.yaml`，建图/导航开发中 |
| 调整 Nav2 局部规划 | `local_planner_wit/src/wit_planner.cpp`、`nav2_lidar_loc_params.yaml`，WIT 自研局部规划器，导航开发中 |


