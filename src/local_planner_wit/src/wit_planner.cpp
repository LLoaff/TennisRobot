#include "wit_planner.h"

PLUGINLIB_EXPORT_CLASS( wit_planner::WitPlanner, nav2_core::Controller)

namespace wit_planner
{
    WitPlanner::WitPlanner(){
        setlocale(LC_ALL,"");//设置中文字符
        _node = std::make_shared<rclcpp::Node>("wit_planner_node");
    }
    WitPlanner::~WitPlanner(){
        
    }
    
    void WitPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &,std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros){
        // RCLCPP_WARN(rclcpp::get_logger("WitPlanner"),"wit_planner configured  完成!");
        // rclcpp::Node::declare_parameter<std::string>("base_frame","base_link");
        _node->declare_parameter<std::string>("base_frame","base_link");
        _node->declare_parameter<float>("kp_x", 0.8);
        _node->declare_parameter<float>("kp_w", 7.0);
        _node->declare_parameter<float>("dist_threshold", 0.2);
        _node->declare_parameter<float>("angle_threshold", 0.2);
        
        _base_frame = _node->get_parameter("base_frame").as_string();
        _kp_x = _node->get_parameter("kp_x").as_double();
        _kp_w = _node->get_parameter("kp_w").as_double();
        _dist_threshold = _node->get_parameter("dist_threshold").as_double();
        _angle_threshold = _node->get_parameter("angle_threshold").as_double();

        _tf_buffer = tf;
        // _base_frame = costmap_ros->getBaseFrameID();
        _costmap_ros = costmap_ros;
    }

    void WitPlanner::cleanup(){
        RCLCPP_WARN(rclcpp::get_logger("WitPlanner"),"cleanup  完成!");
        
    }

    void WitPlanner::activate(){
        RCLCPP_WARN(rclcpp::get_logger("WitPlanner"),"activate  完成!");
        
    }

    void WitPlanner::deactivate(){
        RCLCPP_WARN(rclcpp::get_logger("WitPlanner"),"deactivate  完成!");
        
    }

    void WitPlanner::setPlan(const nav_msgs::msg::Path & path){
        // RCLCPP_WARN(rclcpp::get_logger("WitPlanner"),"setPlan  完成!");
        _global_path = path;
        geometry_msgs::msg::PoseStamped target_pose;

        _target_index = 0;
        _pos_adjust = false;
    }
    //goal_checker 管是否到目标
    geometry_msgs::msg::TwistStamped WitPlanner::computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose,
        const geometry_msgs::msg::Twist & velocity,nav2_core::GoalChecker * goal_checker){
        
        geometry_msgs::msg::TwistStamped cmd_msg;
        geometry_msgs::msg::PoseStamped target_pose;
        geometry_msgs::msg::PoseStamped pose_in_base;
        geometry_msgs::msg::PoseStamped pose_final;
        
        
        int final_index = _global_path.poses.size()-1;
        _global_path.poses[final_index].header.stamp = rclcpp::Time(0);
        _tf_buffer->transform(_global_path.poses[final_index],pose_final,_base_frame);
        
        // 最终朝向角处理
        if(_pos_adjust == false){
            double dx = pose_final.pose.position.x;
            double dy = pose_final.pose.position.y;
            double dist = std::sqrt(dx*dx + dy*dy);
            if(dist < _dist_threshold){
                _pos_adjust = true;
            }
        }
        if(_pos_adjust == true){
            double final_yaw = tf2::getYaw(pose_final.pose.orientation);
            cmd_msg.twist.linear.x = pose_final.pose.position.x * _kp_x;
            cmd_msg.twist.angular.z = final_yaw * _kp_w;

            return cmd_msg;
        }

        for(int i=_target_index;i<_global_path.poses.size();i++){

            _global_path.poses[i].header.stamp = rclcpp::Time(0);
            _tf_buffer->transform(_global_path.poses[i],pose_in_base,_base_frame);

            double dx = pose_in_base.pose.position.x;
            double dy = pose_in_base.pose.position.y;
            double dist = std::sqrt(dx*dx + dy*dy);

            if(dist > _dist_threshold){
                target_pose = pose_in_base;
                _target_index = i;
                break;
            }

            if(i == _global_path.poses.size() - 1){
                target_pose = pose_in_base;
            }
        }
        cmd_msg.twist.linear.x = target_pose.pose.position.x * _kp_x;
        cmd_msg.twist.angular.z = target_pose.pose.position.y * _kp_w;

        // ShowPathImage();
        ShowCostMap(_costmap_ros);
        return cmd_msg;
    }

    void WitPlanner::setSpeedLimit(const double & speed_limit, const bool & percentage){
        RCLCPP_WARN(rclcpp::get_logger("WitPlanner"),"setSpeedLimit  完成!");
        
    }


    void WitPlanner::ShowPathImage(){
        geometry_msgs::msg::PoseStamped pose_in_base;
        
        cv::Mat _base_path_image(600,600,CV_8UC3,cv::Scalar(0,0,0));

        for(int i=0;i<_global_path.poses.size();i++){

            _tf_buffer->transform(_global_path.poses[i],pose_in_base,_base_frame);

            int cv_x = 300 - pose_in_base.pose.position.y*100;
            int cv_y = 300 - pose_in_base.pose.position.x*100;

                    //       图像                圆中心         半径（像素）    颜色
            cv::circle(_base_path_image,cv::Point(cv_x,cv_y),1,cv::Scalar(255,0,255));
        }

        cv::circle(_base_path_image,cv::Point(300,300),1,cv::Scalar(0,255,0));
        cv::line(_base_path_image, cv::Point(65, 300), cv::Point(510, 300), cv::Scalar(0, 255, 0), 1);
        cv::line(_base_path_image, cv::Point(300, 45), cv::Point(300, 555), cv::Scalar(0, 255, 0), 1);

        cv::namedWindow("base_path");
        cv::imshow("base_path", _base_path_image);
        cv::waitKey(1);
    }
    
    void WitPlanner::ShowCostMap(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros){
        nav2_costmap_2d::Costmap2D* costmap = costmap_ros->getCostmap();
        unsigned char* map_data = costmap->getCharMap();
        unsigned int size_x = costmap->getSizeInCellsX();
        unsigned int size_y = costmap->getSizeInCellsY();

        // 使用 OpenCV 绘制代价地图
        cv::Mat map_image(size_y, size_x, CV_8UC3, cv::Scalar(128, 128, 128));
        for (unsigned int y = 0; y < size_y; y++)
        {
            for (unsigned int x = 0; x < size_x; x++)
            {
                int map_index = y * size_x + x;
                unsigned char cost = map_data[map_index];               // 从代价地图数据取值
                cv::Vec3b& pixel = map_image.at<cv::Vec3b>(map_index);  // 获取彩图对应像素地址
                
                if (cost == 0)          // 可通行区域
                    pixel = cv::Vec3b(128, 128, 128); // 灰色
                else if (cost == 254)   // 障碍物
                    pixel = cv::Vec3b(0, 0, 0);       // 黑色
                else if (cost == 253)   // 禁行区域 
                    pixel = cv::Vec3b(255, 255, 0);   // 浅蓝色
                else
                {
                    // 根据灰度值显示从红色到蓝色的渐变
                    unsigned char blue = 255 - cost;
                    unsigned char red = cost;
                    pixel = cv::Vec3b(blue, 0, red);
                }
            }
        }
        // 在代价地图上遍历导航路径点
        for(int i=0;i<_global_path.poses.size();i++)
        {
            geometry_msgs::msg::PoseStamped pose_odom;
            _global_path.poses[i].header.stamp = rclcpp::Time(0);
            _tf_buffer->transform(_global_path.poses[i],pose_odom,"odom");
            double odom_x = pose_odom.pose.position.x;
            double odom_y = pose_odom.pose.position.y;

            double origin_x = costmap->getOriginX();
            double origin_y = costmap->getOriginY();
            double local_x = odom_x - origin_x;
            double local_y = odom_y - origin_y;
            int x = local_x / costmap->getResolution();
            int y = local_y / costmap->getResolution();
            cv::circle(map_image, cv::Point(x,y), 0, cv::Scalar(255,0,255));    // 导航路径点

            if(i >= _target_index && i < _target_index + 5)
            {
                cv::circle(map_image, cv::Point(x,y), 0, cv::Scalar(0,255,255));// 检测路径点
                int map_index = y * size_x + x;
                unsigned char cost = map_data[map_index];

                if(cost >= 253)
                    block_count++;
                if(block_count >= 3){
                    block_count = 0;
                    throw nav2_core::PlannerException("有障碍物-------");
                }

            }
        }

        map_image.at<cv::Vec3b>(size_y/2, size_x/2) = cv::Vec3b(0, 255, 0); // 机器人位置

        // 翻转地图
        cv::Mat flipped_image(size_x, size_y, CV_8UC3, cv::Scalar(128, 128, 128));
        for (unsigned int y = 0; y < size_y; ++y)
        {
            for (unsigned int x = 0; x < size_x; ++x)
            {
                cv::Vec3b& pixel = map_image.at<cv::Vec3b>(y, x);
                flipped_image.at<cv::Vec3b>((size_x - 1 - x), (size_y - 1 - y)) = pixel;
            }
        }
        map_image = flipped_image;

        // 显示代价地图
        // cv::namedWindow("Map");
        // cv::resize(map_image, map_image, cv::Size(size_y*5, size_x*5), 0, 0, cv::INTER_NEAREST);
        // cv::resizeWindow("Map", size_y*5, size_x*5);
        // cv::imshow("Map", map_image);
        // cv::waitKey(1);

    }

};



