#ifndef PURE_PURSUIT_H
#define PURE_PURSUIT_H

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <Eigen/Dense>
#include <string>
#include "path.h"

#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <chrono>
#include <tf2/convert.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/transform_datatypes.h>
#include <std_msgs/msg/string.hpp>

class PurePursuit : public rclcpp::Node {
public:
    PurePursuit();
    ~PurePursuit() {}
    // rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

private:
    double normalizeAngle(double angle);
    void makePath(const nav_msgs::msg::Path& path_msg);
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg);
    bool getPose();
    void detectOobstacle(const sensor_msgs::msg::LaserScan& scan);
    bool checkPosition(const WayPoint& p);
    bool checkHeading(const WayPoint& p);
    double calculateAngVel(const WayPoint& p);
    void calculateVel(const WayPoint& closest_p, const WayPoint& next_p, double& lin_vel, double& ang_vel);
    void track();
    void publishCmdVel(double lin_vel, double ang_vel);
    void publishNextWayPoint(const WayPoint& p);
    bool loadTargetPath(const std::string& path_file, nav_msgs::msg::Path& path_msg);
    void timer_callback();
    void trafficStateCallback(const std_msgs::msg::String::SharedPtr msg);
    void run();
    
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_; // Change to shared_ptr
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_; // Change to shared_ptr
    rclcpp::TimerBase::SharedPtr timer_;

private:
    enum TrackingState {
        IDLE,
        START,
        TRACK,
        FINISH,
    };
    
    enum ColourState {
        GREEN,
        YELLOW,
        RED,
    };

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr next_waypoint_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr target_path_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_list_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr traffic_state_sub_;

    bool obstacle_detected_ = false;
    bool marker_detected_ = false;
    double obstacle_check_x_range_;
    double obstacle_check_y_range_;
    double position_control_tolerance_;
    double angle_control_tolerance_;
    double look_ahead_dist_;
    double position_kp_;
    double angle_kp_;
    double max_lin_vel_;
    double max_ang_vel_;
    float tf_x_;
    float tf_y_;
    float tf_z_;
    float marker_yaw_;

    Eigen::Vector3d cur_pose_ = Eigen::Vector3d::Zero();
    Path path_;
    TrackingState state_ = IDLE;
    ColourState cstate_ = GREEN;
    std::mutex cstate_mutex_;
    double obstacle_distance_;
};

#endif // PURE_PURSUIT_H

