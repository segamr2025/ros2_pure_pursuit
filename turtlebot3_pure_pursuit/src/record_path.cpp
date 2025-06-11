#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <fstream>
#include <string>

class RecordPathNode : public rclcpp::Node {
public:
    RecordPathNode() : Node("record_path") {
        this->declare_parameter<std::string>("path_file", "/home/atic/target_path.txt");
        this->declare_parameter<double>("distance_threshold", 0.05);
        
        this->get_parameter("path_file", path_file_);
        this->get_parameter("distance_threshold", distance_threshold_);
        
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("target_path", 1);
        
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50), std::bind(&RecordPathNode::timer_callback, this));
    }

private:
    void timer_callback() {

        // if (!tf_buffer_->canTransform("map", "base_link", tf2::TimePointZero, nullptr)) 
        // {
        // RCLCPP_WARN(this->get_logger(), "Waiting for transform from map to base_link...");
        // return;
        // }

        geometry_msgs::msg::TransformStamped tf_pose;

        try {
            tf_pose = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
        } catch (tf2::TransformException &ex) {
            RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
            return;
        }

        static double x = tf_pose.transform.translation.x;
        static double y = tf_pose.transform.translation.y;

        double dx = tf_pose.transform.translation.x - x;
        double dy = tf_pose.transform.translation.y - y;
        if (sqrt(dx * dx + dy * dy) > distance_threshold_) {
            x = tf_pose.transform.translation.x;
            y = tf_pose.transform.translation.y;

            geometry_msgs::msg::PoseStamped pose_msg;
            pose_msg.header.stamp = this->now();
            pose_msg.header.frame_id = "map";

            pose_msg.pose.position.x = x;
            pose_msg.pose.position.y = y;
            pose_msg.pose.position.z = 0.0;

            path_msg_.header = pose_msg.header;
            path_msg_.poses.push_back(pose_msg);
            path_pub_->publish(path_msg_);

            // Append to file immediately
            std::ofstream stream(path_file_, std::ios::app);
            if (stream.is_open()) {
                stream << pose_msg.pose.position.x << " " << pose_msg.pose.position.y << std::endl;
                stream.close();
            } else {
                RCLCPP_ERROR(this->get_logger(), "Could not open file: %s", path_file_.c_str());
            }
        }
    }

    std::string path_file_;
    double distance_threshold_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::TimerBase::SharedPtr timer_;
    nav_msgs::msg::Path path_msg_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RecordPathNode>());
    rclcpp::shutdown();
    return 0;
}
