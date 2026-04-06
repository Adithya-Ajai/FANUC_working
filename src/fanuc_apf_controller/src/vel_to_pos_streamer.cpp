#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <Eigen/Dense>
#include <chrono>

// MoveIt 2 Headers
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

using namespace std::chrono_literals;

class VelToPosStreamer : public rclcpp::Node {
private:
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // MoveIt Pointers
    moveit::core::RobotModelPtr robot_model_;
    moveit::core::RobotStatePtr robot_state_;
    const moveit::core::JointModelGroup* joint_model_group_;

    Eigen::VectorXd current_joint_positions_;
    Eigen::VectorXd current_twist_;
    bool initial_joints_received_;

    double loop_rate_hz_;
    double damping_factor_;
    std::vector<std::string> joint_names_;

    void twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        current_twist_(0) = msg->linear.x;
        current_twist_(1) = msg->linear.y;
        current_twist_(2) = msg->linear.z;
        current_twist_(3) = msg->angular.x;
        current_twist_(4) = msg->angular.y;
        current_twist_(5) = msg->angular.z;
    }

    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        // Wait until MoveIt has dynamically loaded the joint names
        if (joint_names_.empty()) return;

        // Safely map the incoming joint states by exact NAME, not by index.
        int matched_joints = 0;
        for (size_t i = 0; i < joint_names_.size(); ++i) {
            auto it = std::find(msg->name.begin(), msg->name.end(), joint_names_[i]);
            if (it != msg->name.end()) {
                int index = std::distance(msg->name.begin(), it);
                current_joint_positions_(i) = msg->position[index];
                matched_joints++;
            }
        }
        
        // Only start the controller once all 6 arm joints have been found and mapped
        if (matched_joints == 6) {
            initial_joints_received_ = true;
        }
    }

    Eigen::MatrixXd calculate_dls_pseudo_inverse(const Eigen::MatrixXd& jacobian) {
        Eigen::MatrixXd J_T = jacobian.transpose();
        Eigen::MatrixXd identity = Eigen::MatrixXd::Identity(jacobian.rows(), jacobian.rows());
        return J_T * (jacobian * J_T + (damping_factor_ * damping_factor_) * identity).inverse();
    }

    Eigen::MatrixXd get_jacobian(const Eigen::VectorXd& joint_positions) {
        if (!robot_state_ || !joint_model_group_) {
            return Eigen::MatrixXd::Identity(6, 6);
        }

        robot_state_->setJointGroupPositions(joint_model_group_, joint_positions);

        Eigen::MatrixXd jacobian;
        Eigen::Vector3d reference_point_position(0.0, 0.0, 0.0);
        const moveit::core::LinkModel* ee_link = joint_model_group_->getLinkModels().back();
        
        robot_state_->getJacobian(joint_model_group_, ee_link, reference_point_position, jacobian);
        return jacobian;
    }

    void control_loop() {
        if (!initial_joints_received_) return;

        double dt = 1.0 / loop_rate_hz_;
        static Eigen::VectorXd target_positions = current_joint_positions_;

        Eigen::MatrixXd J = get_jacobian(current_joint_positions_);
        Eigen::MatrixXd J_inv = calculate_dls_pseudo_inverse(J);
        Eigen::VectorXd joint_velocities = J_inv * current_twist_;

        target_positions = target_positions + (joint_velocities * dt);

        trajectory_msgs::msg::JointTrajectory traj_msg;
        traj_msg.header.stamp = this->now();
        traj_msg.joint_names = joint_names_;

        // ==========================================================
        // POINT 1: The actual movement command
        // ==========================================================
        trajectory_msgs::msg::JointTrajectoryPoint point1;
        for (int i = 0; i < 6; ++i) {
            point1.positions.push_back(target_positions(i));
            point1.velocities.push_back(joint_velocities(i));
        }
        point1.time_from_start.sec = std::floor(dt);
        point1.time_from_start.nanosec = (dt - std::floor(dt)) * 1e9;
        traj_msg.points.push_back(point1);

        // ==========================================================
        // POINT 2: The dummy "stop" point to bypass validation
        // ==========================================================
        trajectory_msgs::msg::JointTrajectoryPoint point2;
        for (int i = 0; i < 6; ++i) {
            // Extrapolate position one more step, but force velocity to 0
            point2.positions.push_back(target_positions(i) + (joint_velocities(i) * dt));
            point2.velocities.push_back(0.0); 
        }
        point2.time_from_start.sec = std::floor(dt * 2.0);
        point2.time_from_start.nanosec = ((dt * 2.0) - std::floor(dt * 2.0)) * 1e9;
        traj_msg.points.push_back(point2);

        // Publish if we have a velocity command, otherwise lock position
        if (current_twist_.norm() > 0.001) {
            traj_pub_->publish(traj_msg);
        } else {
            target_positions = current_joint_positions_; 
        }
    }

public:
    VelToPosStreamer() : Node("vel_to_pos_streamer", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)), 
                         initial_joints_received_(false), loop_rate_hz_(100.0), damping_factor_(0.1) {
        current_joint_positions_ = Eigen::VectorXd::Zero(6);
        current_twist_ = Eigen::VectorXd::Zero(6);
        // Hardcoded strings removed entirely
    }

    void init() {
        RCLCPP_INFO(this->get_logger(), "Loading MoveIt 2 Robot Model...");
        
        robot_model_loader::RobotModelLoader robot_model_loader(shared_from_this(), "robot_description");
        robot_model_ = robot_model_loader.getModel();
        
        if (!robot_model_) {
            RCLCPP_FATAL(this->get_logger(), "Failed to load robot model! Did you pass robot_description?");
            return;
        }

        robot_state_ = std::make_shared<moveit::core::RobotState>(robot_model_);
        joint_model_group_ = robot_model_->getJointModelGroup("manipulator"); 

        // [!] THE FIX: Ask MoveIt exactly what the Fanuc URDF calls these joints
        joint_names_ = joint_model_group_->getActiveJointModelNames();

        RCLCPP_INFO(this->get_logger(), "MoveIt Model Loaded! Dynamic Joints Extracted. Starting Streaming Bridge.");

        twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/apf/cmd_vel", 10, std::bind(&VelToPosStreamer::twist_callback, this, std::placeholders::_1));
        
        joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10, std::bind(&VelToPosStreamer::joint_state_callback, this, std::placeholders::_1));
        
        traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/joint_trajectory_controller/joint_trajectory", 10);

        timer_ = this->create_wall_timer(
            10ms, std::bind(&VelToPosStreamer::control_loop, this));
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VelToPosStreamer>();
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
