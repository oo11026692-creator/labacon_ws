#ifndef MPC_CONTROLLER_NODE_HPP_
#define MPC_CONTROLLER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>
#include <cmath>

// A simple struct to hold vehicle state
struct VehicleState {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    double v = 0.0;
};

class MPCControllerNode : public rclcpp::Node {
public:
    MPCControllerNode();

private:
    // Callbacks
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg);
    void control_timer_callback();

    // Helper functions
    void update_vehicle_state(const nav_msgs::msg::Odometry::SharedPtr msg);

    // ROS-related members
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr control_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    // Vehicle state and path
    VehicleState current_state_;
    nav_msgs::msg::Path::SharedPtr current_path_;
    bool odom_received_ = false;
    bool path_received_ = false;

    // MPC Parameters
    int N_;                // Prediction horizon (number of steps)
    double DT_;            // Time step [s]
    double L_;             // Vehicle wheelbase [m]

    // Cost function weights
    double W_CTE_;         // Weight for cross-track error
    double W_EYAW_;        // Weight for yaw error
    double W_V_;           // Weight for velocity error
    double W_STEER_;       // Weight for steering effort
    double W_ACCEL_;       // Weight for acceleration effort
    double W_DSTEER_;      // Weight for steering rate change
    double W_DACCEL_;      // Weight for acceleration rate change

    // Constraints
    double MAX_STEER_;     // Max steering angle [rad]
    double MAX_ACCEL_;     // Max acceleration [m/s^2]
    double MIN_ACCEL_;     // Min acceleration (max brake) [m/s^2]
    double TARGET_V_;      // Target velocity [m/s]
    double MAX_SPEED_;     // Absolute speed limit [m/s]
    double WHEEL_RADIUS_;  // Drive wheel radius [m]

    // Latency Compensation
    double LATENCY_S_;     // System latency in seconds
    double last_sent_steer_ = 0.0;
    double last_sent_accel_ = 0.0;

    // Simple Solver Parameters
    int NUM_SAMPLES_;      // Number of random sequences to sample
    bool USE_CUDA_FALLBACK_; // Whether to use CUDA fallback sampler
};

#endif // MPC_CONTROLLER_NODE_HPP_
