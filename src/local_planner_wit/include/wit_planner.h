#ifndef WIT_PLANNER_H
#define WIT_PLANNER_H

#include "nav2_core/controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_core/exceptions.hpp"
#include "rclcpp/rclcpp.hpp"
namespace wit_planner
{

class WitPlanner : public nav2_core::Controller{
public:
    WitPlanner();
    ~WitPlanner();
    
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &,std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)override;

    void cleanup()override;

    void activate()override;

    void deactivate()override;

    void setPlan(const nav_msgs::msg::Path & path)override;

    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose,
        const geometry_msgs::msg::Twist & velocity,nav2_core::GoalChecker * goal_checker) override;

    void setSpeedLimit(const double & speed_limit, const bool & percentage)override;

private:
    void ShowPathImage();
    void ShowCostMap(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros);
    bool _pos_adjust;
    int _target_index;
    double _kp_x;
    double _kp_w;
    double _dist_threshold;
    double _angle_threshold;
    int block_count=0; // 错误触发点的数量
    rclcpp::Node::SharedPtr _node;
    nav_msgs::msg::Path _global_path; // setPlan中的全局路径
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> _costmap_ros;
    std::shared_ptr<tf2_ros::Buffer> _tf_buffer;
    std::string _base_frame = "base_link";
};
};

#endif