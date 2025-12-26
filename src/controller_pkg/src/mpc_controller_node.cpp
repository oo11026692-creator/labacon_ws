#include "mpc_controller_node.hpp"
#include "mpc_solver.cuh" // For MPC solvers
#include <tf2/utils.h>
#include <algorithm>

// Constructor
MPCControllerNode::MPCControllerNode() : Node("mpc_controller_node") {
    // Declare parameters
    this->declare_parameter("prediction_horizon_n", 20);
    this->declare_parameter("time_step_dt", 0.1);
    this->declare_parameter("vehicle_wheelbase_l", 1.04);
    this->declare_parameter("target_velocity", 5.0/3.6);
    this->declare_parameter("max_speed_kmh", 5.0);
    this->declare_parameter("wheel_radius_m", 0.165);
    this->declare_parameter("system_latency_s", 0.1); // Added for latency compensation

    this->declare_parameter("w_cte", 3000.0);
    this->declare_parameter("w_eyaw", 3000.0);
    this->declare_parameter("w_v", 100.0);
    this->declare_parameter("w_steer", 50.0);
    this->declare_parameter("w_accel", 50.0);
    this->declare_parameter("w_dsteer", 500.0);
    this->declare_parameter("w_daccel", 50.0);

    this->declare_parameter("max_steer_rad", 0.436); // ~25 degrees
    this->declare_parameter("max_accel_ms2", 2.0);
    this->declare_parameter("min_accel_ms2", -3.0);

    this->declare_parameter("solver_num_samples", 500);
    this->declare_parameter("use_cuda_fallback", true);

    // Get parameters
    N_ = this->get_parameter("prediction_horizon_n").as_int();
    DT_ = this->get_parameter("time_step_dt").as_double();
    L_ = this->get_parameter("vehicle_wheelbase_l").as_double();
    TARGET_V_ = this->get_parameter("target_velocity").as_double();
    MAX_SPEED_ = this->get_parameter("max_speed_kmh").as_double() / 3.6;
    MAX_SPEED_ = std::max(0.1, MAX_SPEED_);
    TARGET_V_ = std::clamp(TARGET_V_, 0.0, MAX_SPEED_);
    WHEEL_RADIUS_ = this->get_parameter("wheel_radius_m").as_double();
    WHEEL_RADIUS_ = std::max(0.05, WHEEL_RADIUS_);
    LATENCY_S_ = this->get_parameter("system_latency_s").as_double(); // Added for latency compensation

    W_CTE_ = this->get_parameter("w_cte").as_double();
    W_EYAW_ = this->get_parameter("w_eyaw").as_double();
    W_V_ = this->get_parameter("w_v").as_double();
    W_STEER_ = this->get_parameter("w_steer").as_double();
    W_ACCEL_ = this->get_parameter("w_accel").as_double();
    W_DSTEER_ = this->get_parameter("w_dsteer").as_double();
    W_DACCEL_ = this->get_parameter("w_daccel").as_double();

    MAX_STEER_ = this->get_parameter("max_steer_rad").as_double();
    MAX_ACCEL_ = this->get_parameter("max_accel_ms2").as_double();
    MIN_ACCEL_ = this->get_parameter("min_accel_ms2").as_double();

    NUM_SAMPLES_ = this->get_parameter("solver_num_samples").as_int();
    USE_CUDA_FALLBACK_ = this->get_parameter("use_cuda_fallback").as_bool();
    if (USE_CUDA_FALLBACK_ && !is_cuda_available()) {
        RCLCPP_WARN(this->get_logger(), "CUDA 장치를 찾을 수 없어 GPU 폴백을 비활성화합니다.");
        USE_CUDA_FALLBACK_ = false;
    }

    // Subscribers and Publisher
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/odometry/filtered", 10, std::bind(&MPCControllerNode::odom_callback, this, std::placeholders::_1));
    path_sub_ = this->create_subscription<nav_msgs::msg::Path>("/global_path", 10, std::bind(&MPCControllerNode::path_callback, this, std::placeholders::_1));
    control_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    control_timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&MPCControllerNode::control_timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "MPC Controller Node (CUDA) with Latency Compensation has been initialized.");
}

// Update vehicle state from odometry
void MPCControllerNode::update_vehicle_state(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_state_.x = msg->pose.pose.position.x;
    current_state_.y = msg->pose.pose.position.y;
    current_state_.v = msg->twist.twist.linear.x;
    
    tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_state_.yaw = yaw;
    
    odom_received_ = true;
}

// Odometry Callback
void MPCControllerNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    update_vehicle_state(msg);
}

// Path Callback
void MPCControllerNode::path_callback(const nav_msgs::msg::Path::SharedPtr msg) {
    current_path_ = msg;
    path_received_ = true;
}

// Main control loop timer
void MPCControllerNode::control_timer_callback() {
    if (!odom_received_ || !path_received_ || current_path_->poses.empty()) {
        RCLCPP_WARN_ONCE(this->get_logger(), "Waiting for odometry and path...");
        return; // Wait for all data
    }

    // === Start of Latency Compensation ===
    VehicleState predicted_state = current_state_;
    if (LATENCY_S_ > 0.0) {
        // Predict state after latency using the last sent commands
        predicted_state.x += current_state_.v * std::cos(current_state_.yaw) * LATENCY_S_;
        predicted_state.y += current_state_.v * std::sin(current_state_.yaw) * LATENCY_S_;
        predicted_state.yaw += current_state_.v / L_ * std::tan(last_sent_steer_) * LATENCY_S_;
        predicted_state.v += last_sent_accel_ * LATENCY_S_;
    }
    // === End of Latency Compensation ===

    // Solve MPC using the predicted state
    std::vector<double> solution = solve_mpc_optimal(
        predicted_state, current_path_->poses,
        N_, DT_, L_, TARGET_V_,
        W_CTE_, W_EYAW_, W_V_,
        W_STEER_, W_ACCEL_, W_DSTEER_, W_DACCEL_,
        MAX_STEER_, MAX_ACCEL_, MIN_ACCEL_,
        MAX_SPEED_
    );

    if (solution.size() < 2 && USE_CUDA_FALLBACK_) {
        solution = solve_mpc_cuda(
            predicted_state, current_path_->poses,
            N_, DT_, L_, TARGET_V_,
            W_CTE_, W_EYAW_, W_V_,
            W_STEER_, W_ACCEL_, W_DSTEER_, W_DACCEL_,
            MAX_STEER_, MAX_ACCEL_, MIN_ACCEL_,
            NUM_SAMPLES_
        );
    }

    if (solution.size() < 2) {
        RCLCPP_WARN(this->get_logger(), "MPC solver returned insufficient data; holding current command.");
        return;
    }

    // Extract first control command
    double steer = std::clamp(solution[0], -MAX_STEER_, MAX_STEER_);
    double accel = std::clamp(solution[1], MIN_ACCEL_, MAX_ACCEL_);

    // Clamp steering to physical limits and compute equivalent yaw rate
    double next_velocity_candidate = predicted_state.v + accel * DT_;
    double min_velocity_step = predicted_state.v + MIN_ACCEL_ * DT_;
    double max_velocity_step = predicted_state.v + MAX_ACCEL_ * DT_;
    double next_velocity = std::clamp(
        next_velocity_candidate,
        std::min(min_velocity_step, max_velocity_step),
        std::max(min_velocity_step, max_velocity_step)
    );
    next_velocity = std::clamp(next_velocity, 0.0, MAX_SPEED_);

    // Estimate drive wheel angular velocity (rad/s) for diagnostics
    double drive_wheel_omega = next_velocity / WHEEL_RADIUS_;
    (void)drive_wheel_omega;

    // Protect against extremely small wheelbase or NaN tan results
    double yaw_rate = 0.0;
    if (std::abs(L_) > 1e-6) {
        yaw_rate = next_velocity * std::tan(steer) / L_;
    }

    // === Update last sent commands before publishing ===
    last_sent_steer_ = steer;
    last_sent_accel_ = accel;

    // Publish control command
    auto twist_msg = std::make_unique<geometry_msgs::msg::Twist>();
    twist_msg->linear.x = next_velocity;
    twist_msg->angular.z = yaw_rate;
    control_pub_->publish(std::move(twist_msg));
}

// Main function
int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MPCControllerNode>());
    rclcpp::shutdown();
    return 0;
}
