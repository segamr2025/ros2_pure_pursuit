#include "pure_pursuit.h"
#include <iostream>
#include <fstream>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <vector>
#include <cmath>
#include <chrono>
#include <tf2/convert.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/transform_datatypes.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <std_msgs/msg/string.hpp>

PurePursuit::PurePursuit()
        : Node("pure_pursuit"), 
        tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
        tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)) {
        this->declare_parameter<std::string>("pose_topic", "pose");
        this->declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
        this->declare_parameter<std::string>("path_topic", "target_path");
        this->declare_parameter<std::string>("scan_topic", "scan");

        this->declare_parameter<double>("obstacle_check_x_range", 0.135);
        this->declare_parameter<double>("obstacle_check_y_range", 0.14);
        this->declare_parameter<double>("position_control_tolerance", 0.01);
        this->declare_parameter<double>("angle_control_tolerance", 0.3);
        this->declare_parameter<double>("max_lin_vel", 0.5);
        this->declare_parameter<double>("max_ang_vel", M_PI);
        this->declare_parameter<double>("position_kp", 1.0);
        this->declare_parameter<double>("angle_kp", 8.75);
        this->declare_parameter<double>("look_ahead_dist", 0.10);


        this->get_parameter("obstacle_check_x_range", obstacle_check_x_range_);
        this->get_parameter("obstacle_check_y_range", obstacle_check_y_range_);
        this->get_parameter("position_control_tolerance", position_control_tolerance_);
        this->get_parameter("angle_control_tolerance", angle_control_tolerance_);
        this->get_parameter("max_lin_vel", max_lin_vel_);
        this->get_parameter("max_ang_vel", max_ang_vel_);
        this->get_parameter("position_kp", position_kp_);
        this->get_parameter("angle_kp", angle_kp_);
        this->get_parameter("look_ahead_dist", look_ahead_dist_);

        
        // Create publishers
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(this->get_parameter("cmd_vel_topic").as_string(), 1);
        next_waypoint_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("next_waypoint", 1);
        target_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("target_path", 1);

        timer_ = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&PurePursuit::timer_callback, this));
        // Create subscribers

        auto default_qos = rclcpp::QoS(rclcpp::SystemDefaultsQoS());
        laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", default_qos,
            std::bind(&PurePursuit::scanCallback, this, std::placeholders::_1)
        );

	traffic_state_sub_ = this->create_subscription<std_msgs::msg::String>(
            "traffic_light_state", 10, 
            std::bind(&PurePursuit::trafficStateCallback, this, std::placeholders::_1));	
	
        nav_msgs::msg::Path path_msg;
        if (loadTargetPath("/home/atic/target_path.txt", path_msg)) {
            makePath(path_msg);
            target_path_pub_->publish(path_msg);
            state_ = START; // state_ = START by default
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to load path file!");
        }
        
        
        RCLCPP_INFO(this->get_logger(), "Started Pure Pursuit Node");
    }

bool PurePursuit::loadTargetPath(const std::string &path_file, nav_msgs::msg::Path &path_msg) {
    std::ifstream stream(path_file);
    if (!stream) {
        RCLCPP_ERROR(this->get_logger(), "could not open %s", path_file.c_str());
        return false;
    }

    std::string str;
    while (std::getline(stream, str)) {
        std::stringstream ss(str);
        double x, y;
        ss >> x >> y;

        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.stamp = this->now();
        pose_msg.header.frame_id = "map";

        pose_msg.pose.position.x = x;
        pose_msg.pose.position.y = y;
        pose_msg.pose.position.z = 0.0;
        RCLCPP_INFO(this->get_logger(), "x: %f, y: %f", x, y);

        path_msg.header = pose_msg.header;
        path_msg.poses.push_back(pose_msg);
    }
    return true;
}

double PurePursuit::normalizeAngle(double angle) {
    RCLCPP_INFO(this->get_logger(), "Angle: %f", angle);
    while (angle >= M_PI) {
        angle -= 2 * M_PI;
    }
    while (angle <= -M_PI) {
        angle += 2 * M_PI;
    }
    return angle;
}

bool PurePursuit::getPose() {
    geometry_msgs::msg::TransformStamped tf_msg;
    try {
        tf_buffer_->canTransform("map", "base_link", rclcpp::Time(0), rclcpp::Duration(1.0));
        tf_msg = tf_buffer_->lookupTransform("map", "base_link", rclcpp::Time(0));
    }
    catch (tf2::TransformException& e) {
        RCLCPP_ERROR(this->get_logger(), "%s", e.what());
        return false;
    }

    cur_pose_(0) = tf_msg.transform.translation.x;
    cur_pose_(1) = tf_msg.transform.translation.y;
    
    double X = tf_msg.transform.translation.x;
    double Y = tf_msg.transform.translation.x; 

    // Convert rotation to a tf2::Quaternion
    tf2::Quaternion quat;
    tf2::fromMsg(tf_msg.transform.rotation, quat);

    double yaw = std::atan2(2.0 * (quat.getZ() * quat.getW() + quat.getX() * quat.getY()),
                             1.0 - 2.0 * (quat.getY() * quat.getY() + quat.getZ() * quat.getZ()));
    cur_pose_(2) = yaw;

    RCLCPP_INFO(this->get_logger(), "cur_pose_(2): %f", cur_pose_(2));
    RCLCPP_INFO(this->get_logger(), "x: %f, y: %f", X, Y);

    return true;
}

void PurePursuit::detectOobstacle(const sensor_msgs::msg::LaserScan& scan) {
    obstacle_distance_ = std::numeric_limits<double>::max();
    int ranges = scan.ranges.size();
    for (int i = 0; i < ranges; ++i) {
        if (scan.ranges[i] < scan.range_min)
            continue;

        double angle = scan.angle_min + i * scan.angle_increment;
        double x = scan.ranges[i] * cos(angle);
        double y = scan.ranges[i] * sin(angle);

        if (x > 0 && fabs(y) < obstacle_check_y_range_) {
            if(x < obstacle_distance_) {
                obstacle_distance_ = x;
            }
        }
    }

    RCLCPP_INFO(this->get_logger(), "Obstacle detection loaded");
}

bool PurePursuit::checkHeading(const WayPoint& p) {
    double error = normalizeAngle(p.heading - cur_pose_(2));
    static int check_cnt = 0;

    if (fabs(error) < angle_control_tolerance_) {
        check_cnt++;
        if (check_cnt > 10) {
            check_cnt = 0;
            return true;
        }
        else {
            return false;
        }
    }
    else {
        check_cnt = 0;
        return false;
    }
}

bool PurePursuit::checkPosition(const WayPoint& p) {
    double error = cos(cur_pose_(2)) * (p.position(0) - cur_pose_(0)) +
                   sin(cur_pose_(2)) * (p.position(1) - cur_pose_(1));
    static int check_cnt = 0;

    if (fabs(error) < position_control_tolerance_) {
        check_cnt++;
        if (check_cnt > 10) {
            check_cnt = 0;
            return true;
        }
        else {
            return false;
        }
    }
    else {
        check_cnt = 0;
        return false;
    }
}

double PurePursuit::calculateAngVel(const WayPoint& p) {
    double error = normalizeAngle(p.heading - cur_pose_(2));
    double ang_vel = error * angle_kp_;
    if (ang_vel > 0) {
        ang_vel = std::min(ang_vel, max_ang_vel_);
    }
    else {
        ang_vel = std::max(ang_vel, -max_ang_vel_);
    }
    RCLCPP_INFO(this->get_logger(), "angle velocity: %f, error: %f, angle_kp: %f", ang_vel, error, angle_kp_);
    return ang_vel;
}

void PurePursuit::calculateVel(const WayPoint& closest_p, const WayPoint& next_p, double& lin_vel, double& ang_vel) {
    RCLCPP_INFO(this->get_logger(), "Velocity loaded 1");
    double dx = cos(cur_pose_(2)) * (next_p.position(0) - cur_pose_(0)) +
                sin(cur_pose_(2)) * (next_p.position(1) - cur_pose_(1));
    double dy = -sin(cur_pose_(2)) * (next_p.position(0) - cur_pose_(0)) +
                cos(cur_pose_(2)) * (next_p.position(1) - cur_pose_(1));
    double ds = sqrt(dx * dx + dy * dy);
    RCLCPP_INFO(this->get_logger(), "dx: %f, obstacle_distance_: %f, obstacle_check_x_range_: %f", dx, obstacle_distance_, obstacle_check_x_range_);

    RCLCPP_INFO(this->get_logger(), "Velocity loaded 2");
    //if (obstacle_distance_ < dx && obstacle_distance_ < obstacle_check_x_range_)
    if (obstacle_distance_ < obstacle_check_x_range_) {
        RCLCPP_INFO(this->get_logger(), "dx: %f, obstacle_distance_: %f, obstacle_check_x_range_: %f", dx, obstacle_distance_, obstacle_check_x_range_);
        lin_vel = 0.0;  
        ang_vel = 0.0;
        RCLCPP_INFO(this->get_logger(), "Velocity loaded 3");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Velocity loaded 4");

    lin_vel = 0.06;

    if (fabs(dy) < 1e-3) {
        ang_vel = 0.0;
        RCLCPP_INFO(this->get_logger(), "ang_vel in Velocity loaded 5: %f", ang_vel);
    }
    else {
        double rho = ds * ds / (2 * dy);
        ang_vel = lin_vel / rho;
        RCLCPP_INFO(this->get_logger(), "ang_vel in Velocity loaded 6: %f", ang_vel);
    }

    if (fabs(normalizeAngle(closest_p.heading - next_p.heading)) < 1e-3) {
        ang_vel = angle_kp_ * ang_vel;
        RCLCPP_INFO(this->get_logger(), "Velocity loaded 7: %f", ang_vel);
    }

    if (ang_vel > 0) {
        ang_vel = std::min(ang_vel, max_ang_vel_);
        RCLCPP_INFO(this->get_logger(), "Velocity loaded 8: %f", ang_vel);
    }
    else {
        ang_vel = std::max(ang_vel, -max_ang_vel_);
        RCLCPP_INFO(this->get_logger(), "Velocity loaded 9: %f", ang_vel);
    }
    
}

void PurePursuit::makePath(const nav_msgs::msg::Path &path_msg) {
    path_.clear();
    int n = path_msg.poses.size();
    for (int i = 0; i < n - 1; ++i) {
        Eigen::Vector2d position(path_msg.poses[i].pose.position.x,
                                path_msg.poses[i].pose.position.y);

        double dx = path_msg.poses[i + 1].pose.position.x - position(0);
        double dy = path_msg.poses[i + 1].pose.position.y - position(1);
        double theta = atan2(dy, dx);

        WayPoint p(position, theta);
        path_.push_back(p);
        RCLCPP_INFO(this->get_logger(), "x,y,t: %f %f %f", path_msg.poses[i].pose.position.x, path_msg.poses[i].pose.position.y, theta);
        //std::cout << "x,y,t" << position.x << position.y << theta << "\n";
    }

    Eigen::Vector2d position(path_msg.poses[n - 1].pose.position.x,
                            path_msg.poses[n - 1].pose.position.y);
    double theta = path_.getEndPoint().heading;
    WayPoint p(position, theta);
    path_.push_back(p);

    for (int i = 0; i < path_.size(); ++i) {
        WayPoint wp = path_.waypoints_[i];
        RCLCPP_INFO(this->get_logger(), "x: %f, y: %f", wp.position(0), wp.position(1));
    }
    RCLCPP_INFO(this->get_logger(), "1) path_.getStartPoint().id: %f", path_.getStartPoint().id);
    RCLCPP_INFO(this->get_logger(), "2 int) path_.getEndPoint().id: %d", path_.getEndPoint().id);
    RCLCPP_INFO(this->get_logger(), "x: %f, y: %f", path_.getEndPoint().position(0), path_.getEndPoint().position(1));
}

void PurePursuit::scanCallback(std::shared_ptr<sensor_msgs::msg::LaserScan> scan_msg) {
RCLCPP_INFO(this->get_logger(), "Scancallback loaded");
if (state_ == IDLE)
    return;
detectOobstacle(*scan_msg);
}

void PurePursuit::trafficStateCallback(const std_msgs::msg::String::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received traffic light state in callback: %s", msg->data.c_str());

    if (msg->data == "RED"){
        cstate_ = RED;
        //RCLCPP_INFO(this->get_logger(), "Red");
    }
    else if (msg->data == "YELLOW"){
        cstate_ = YELLOW;
        //RCLCPP_INFO(this->get_logger(), "Yellow");
    }
    else if (msg->data == "GREEN"){
        cstate_ = GREEN;
        //RCLCPP_INFO(this->get_logger(), "Green");
    }
}

void PurePursuit::track() {
    double lin_vel = 0, ang_vel = 0;
    static WayPoint closest_waypoint, next_waypoint;
    RCLCPP_INFO(this->get_logger(), "track loaded");

    if (!getPose()) {
        return;
    }

    switch (state_) {
        case IDLE: {
            break;
        }
        case START: {
            RCLCPP_INFO(this->get_logger(), "Start state");
            WayPoint start_point = path_.getStartPoint();
            if (checkHeading(start_point)) {
                closest_waypoint = path_.getStartPoint();
                next_waypoint = path_.findNextPoint(closest_waypoint, look_ahead_dist_);
                RCLCPP_INFO(this->get_logger(), "closest_waypoint.id: %d", closest_waypoint.id);
                state_ = TRACK;
            }
            else {
                ang_vel = calculateAngVel(start_point);
            }
            break;
        }

        case TRACK: {
            RCLCPP_INFO(this->get_logger(), "closest_waypoint.id: %d, path_.getEndPoint().id: %d", closest_waypoint.id, path_.getEndPoint().id);
            if (closest_waypoint.id +1 >= path_.getEndPoint().id) 
            {
                closest_waypoint = path_.getEndPoint();
                next_waypoint = path_.findNextPoint(closest_waypoint, look_ahead_dist_);
                calculateVel(closest_waypoint, next_waypoint, lin_vel, ang_vel);
                std::cout << "closest_waypoint.id" << closest_waypoint.id << "\n";

                state_ = FINISH;
                std::cout << "state:TRACK->F \n";
                RCLCPP_INFO(this->get_logger(), "1");
            }
            else if (closest_waypoint.id == path_.getEndPoint().id){
                state_ = FINISH;
                std::cout << "state:TRACK->F \n";
                RCLCPP_INFO(this->get_logger(), "2");
            }
            else  {
                closest_waypoint = path_.findClosestPoint(cur_pose_, closest_waypoint.id);
                next_waypoint = path_.findNextPoint(closest_waypoint, look_ahead_dist_);

                RCLCPP_INFO(this->get_logger(), "closest_waypoint.id: %d, x: %f, y: %f", closest_waypoint.id, closest_waypoint.position(0), closest_waypoint.position(1));
                RCLCPP_INFO(this->get_logger(), "next_waypoint.id: %d, x: %f, y: %f", next_waypoint.id, next_waypoint.position(0), next_waypoint.position(1));

                calculateVel(closest_waypoint, next_waypoint, lin_vel, ang_vel);
                RCLCPP_INFO(this->get_logger(), "30");
            }
            RCLCPP_INFO(this->get_logger(), "Track state");
            break;
        }

        case FINISH: {      
            lin_vel=0;
            ang_vel=0;
            RCLCPP_INFO(this->get_logger(), "Finished");
            break;
        }
    }

    publishCmdVel(lin_vel, ang_vel);
    publishNextWayPoint(next_waypoint);
    RCLCPP_INFO(this->get_logger(), "lin_vel: %f, ang_vel: %f", lin_vel, ang_vel);
}

void PurePursuit::publishNextWayPoint(const WayPoint& p) {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = this->now();
    pose_msg.header.frame_id = "map";
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, p.heading);
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();
    pose_msg.pose.position.x = p.position(0);
    pose_msg.pose.position.y = p.position(1);
    pose_msg.pose.position.z = 0.0;

    next_waypoint_pub_->publish(pose_msg);
}

void PurePursuit::publishCmdVel(double lin_vel, double ang_vel) {
    geometry_msgs::msg::Twist vel_msg;
    RCLCPP_INFO(this->get_logger(), "angle velocity: %f", ang_vel);
    vel_msg.linear.x = lin_vel;
    vel_msg.linear.y = 0.0;
    vel_msg.linear.z = 0.0;
    vel_msg.angular.x = 0.0;
    vel_msg.angular.y = 0.0;
    vel_msg.angular.z = ang_vel;
    RCLCPP_INFO(this->get_logger(), "Publlished cmd_vel");

    cmd_vel_pub_->publish(vel_msg);
}

void PurePursuit::timer_callback() {
    rclcpp::WallRate rate(50);
    // while (rclcpp::ok()) {
    //     track(); // Call your tracking function
    //     rate.sleep();
    // }
    track();
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PurePursuit>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
