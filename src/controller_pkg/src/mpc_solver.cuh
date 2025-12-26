#ifndef MPC_SOLVER_CUH_
#define MPC_SOLVER_CUH_

#include "mpc_controller_node.hpp"
#include <vector>

// This is the main host function that will be called from the C++ node.
// It will manage CUDA memory, launch the kernel, and return the best result.
std::vector<double> solve_mpc_cuda(
    const VehicleState& current_state,
    const std::vector<geometry_msgs::msg::PoseStamped>& target_path,
    // MPC Parameters
    int N, double DT, double L, double TARGET_V,
    // Cost weights
    double W_CTE, double W_EYAW, double W_V, 
    double W_STEER, double W_ACCEL, double W_DSTEER, double W_DACCEL,
    // Constraints
    double MAX_STEER, double MAX_ACCEL, double MIN_ACCEL,
    // Solver params
    int NUM_SAMPLES
);

std::vector<double> solve_mpc_optimal(
    const VehicleState& current_state,
    const std::vector<geometry_msgs::msg::PoseStamped>& target_path,
    int N, double DT, double L, double TARGET_V,
    double W_CTE, double W_EYAW, double W_V,
    double W_STEER, double W_ACCEL, double W_DSTEER, double W_DACCEL,
    double MAX_STEER, double MAX_ACCEL, double MIN_ACCEL,
    double MAX_SPEED
);

bool is_cuda_available();

#endif // MPC_SOLVER_CUH_
