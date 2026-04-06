#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <fstream>
#include <vector>
#include <cmath>

using namespace std::chrono_literals;

class AvoidanceEngine : public rclcpp::Node {
public:
    AvoidanceEngine() : Node("avoidance_engine") {
        // 1. Declare and read the trajectory file parameter
        this->declare_parameter<std::string>("trajectory_file_path", "");
        std::string traj_path = this->get_parameter("trajectory_file_path").as_string();

        if (traj_path.empty()) {
            RCLCPP_ERROR(this->get_logger(), "No trajectory file provided! Check launch file.");
            rclcpp::shutdown();
            return;
        }

        // 2. Load Trajectory
        load_trajectory(traj_path);

        // 3. TF2 Setup (To track the robot's current position)
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 4. Subscriptions & Publishers
        sub_obstacle_ = this->create_subscription<geometry_msgs::msg::Point>(
            "/human_skeleton/wrist", 10,
            std::bind(&AvoidanceEngine::obstacle_callback, this, std::placeholders::_1));

        pub_twist_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/servo_node/delta_twist_cmds", 10);

        // 5. Control Loop Timer (Runs at 50Hz)
        timer_ = this->create_wall_timer(
            20ms, std::bind(&AvoidanceEngine::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "Avoidance Engine initialized. Following: %s", traj_path.c_str());
    }

private:
    std::vector<geometry_msgs::msg::Point> waypoints_;
    size_t current_wp_index_ = 0;
    geometry_msgs::msg::Point latest_obstacle_;
    bool obstacle_detected_ = false;
    rclcpp::Time last_obstacle_time_;

    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_obstacle_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_twist_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

    void load_trajectory(const std::string& filename) {
        std::ifstream file(filename);
        if (!file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open trajectory file at %s", filename.c_str());
            return;
        }
        
        double x, y, z;
        while (file >> x >> y >> z) {
            geometry_msgs::msg::Point p;
            p.x = x; p.y = y; p.z = z;
            waypoints_.push_back(p);
        }
        RCLCPP_INFO(this->get_logger(), "Successfully loaded %zu waypoints.", waypoints_.size());
    }

    void obstacle_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
        latest_obstacle_ = *msg;
        obstacle_detected_ = true;
        last_obstacle_time_ = this->now();
    }

    void control_loop() {
        if (waypoints_.empty() || current_wp_index_ >= waypoints_.size()) {
            return; // Path finished or not loaded
        }

        auto twist = geometry_msgs::msg::TwistStamped();
        twist.header.stamp = this->now();
        twist.header.frame_id = "base_link";

        // 1. Get current robot position
        geometry_msgs::msg::TransformStamped transformStamped;
        try {
            transformStamped = tf_buffer_->lookupTransform(
                "base_link", "flange", tf2::TimePointZero);
        } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_SKIPFIRST_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "Awaiting TF data... %s", ex.what());
            return; 
        }

        double current_x = transformStamped.transform.translation.x;
        double current_y = transformStamped.transform.translation.y;
        double current_z = transformStamped.transform.translation.z;

        // 2. Attractive Velocity (Pull towards waypoint)
        geometry_msgs::msg::Point target = waypoints_[current_wp_index_];
        double dx_att = target.x - current_x;
        double dy_att = target.y - current_y;
        double dz_att = target.z - current_z;
        
        double dist_to_target = std::sqrt(dx_att*dx_att + dy_att*dy_att + dz_att*dz_att);

        if (dist_to_target < 0.05) { // 5cm tolerance to move to next point
            current_wp_index_++;
            RCLCPP_INFO(this->get_logger(), "Reached waypoint %zu. Moving to next.", current_wp_index_);
            return;
        }

        double k_att = 0.5; // Gain for path following speed
        double v_x = (dx_att / dist_to_target) * k_att;
        double v_y = (dy_att / dist_to_target) * k_att;
        double v_z = (dz_att / dist_to_target) * k_att;

        // 3. Repulsive Velocity (Push away from human)
        if (obstacle_detected_ && (this->now() - last_obstacle_time_).seconds() > 1.0) {
            obstacle_detected_ = false; // Clear stale obstacle data
        }

        if (obstacle_detected_) {
            double dx_rep = current_x - latest_obstacle_.x;
            double dy_rep = current_y - latest_obstacle_.y;
            double dz_rep = current_z - latest_obstacle_.z;
            
            double dist_to_obs = std::sqrt(dx_rep*dx_rep + dy_rep*dy_rep + dz_rep*dz_rep);

            if (dist_to_obs < 0.5) { // 50cm danger threshold
                double k_rep = 1.0; 
                double push_strength = k_rep * (0.5 - dist_to_obs); 
                
                v_x += (dx_rep / dist_to_obs) * push_strength;
                v_y += (dy_rep / dist_to_obs) * push_strength;
                v_z += (dz_rep / dist_to_obs) * push_strength;
                
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500, "Avoiding Human Obstacle!");
            }
        }

        // 4. Publish commands to MoveIt Servo
        twist.twist.linear.x = v_x;
        twist.twist.linear.y = v_y;
        twist.twist.linear.z = v_z;

        pub_twist_->publish(twist);
    }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AvoidanceEngine>());
    rclcpp::shutdown();
    return 0;
}
