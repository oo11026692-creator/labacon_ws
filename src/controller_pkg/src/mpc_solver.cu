#include "mpc_solver.cuh"
#include <cuda_runtime.h>
#include <vector>
#include <random>
#include <algorithm>
#include <iostream>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace {

bool check_cuda(cudaError_t err, const char* context) {
    if (err != cudaSuccess) {
        std::cerr << "[mpc_solver_cuda] " << context << " failed: "
                  << cudaGetErrorString(err) << std::endl;
        return false;
    }
    return true;
}

} // namespace

// Simple struct for device-side path points
struct PathPoint {
    double x;
    double y;
    double yaw;
};

// ===================================================================
// == 2. DEVICE (GPU) CODE
// ===================================================================

__device__ double find_nearest_path_point_dist_and_yaw(const VehicleState& state, const PathPoint* d_path, int path_size, double& eyaw) {
    double min_dist_sq = 1e20;
    double target_yaw = 0;

    for (int i = 0; i < path_size; ++i) {
        double dx = state.x - d_path[i].x;
        double dy = state.y - d_path[i].y;
        double dist_sq = dx * dx + dy * dy;
        if (dist_sq < min_dist_sq) {
            min_dist_sq = dist_sq;
            target_yaw = d_path[i].yaw;
        }
    }

    eyaw = state.yaw - target_yaw;
    eyaw = atan2(sin(eyaw), cos(eyaw)); // Normalize angle
    return sqrt(min_dist_sq);
}

__global__ void mpc_cost_kernel(
    // Inputs
    VehicleState start_state,
    const PathPoint* d_path, int path_size,
    const double* d_steer_samples, const double* d_accel_samples,
    // Outputs
    double* d_costs,
    // MPC Parameters
    int N, double DT, double L, double TARGET_V,
    double W_CTE, double W_EYAW, double W_V, 
    double W_STEER, double W_ACCEL, double W_DSTEER, double W_DACCEL,
    int num_samples
) {
    int tid = blockIdx.x * blockDim.x + threadIdx.x;

    if (tid >= num_samples) {
        return;
    }

    // Each thread processes one sample sequence
    const double* steer_inputs = &d_steer_samples[tid * N];
    const double* accel_inputs = &d_accel_samples[tid * N];

    // --- Predict Trajectory ---
    VehicleState current_state = start_state;
    double total_cost = 0.0;

    for (int i = 0; i < N; ++i) {
        // Kinematic Bicycle Model
        double steer = steer_inputs[i];
        double accel = accel_inputs[i];
        current_state.x += current_state.v * cos(current_state.yaw) * DT;
        current_state.y += current_state.v * sin(current_state.yaw) * DT;
        current_state.yaw += (current_state.v / L) * tan(steer) * DT;
        current_state.v += accel * DT;

        // --- Calculate Costs for this step ---
        double eyaw = 0;
        double cte = find_nearest_path_point_dist_and_yaw(current_state, d_path, path_size, eyaw);
        double ev = current_state.v - TARGET_V;

        total_cost += W_CTE * cte * cte;
        total_cost += W_EYAW * eyaw * eyaw;
        total_cost += W_V * ev * ev;
        total_cost += W_STEER * steer * steer;
        total_cost += W_ACCEL * accel * accel;

        // Rate of change costs
        if (i > 0) {
            double dsteer = steer - steer_inputs[i-1];
            double daccel = accel - accel_inputs[i-1];
            total_cost += W_DSTEER * dsteer * dsteer;
            total_cost += W_DACCEL * daccel * daccel;
        }
    }

    d_costs[tid] = total_cost;
}

// ===================================================================
// == 1. HOST (CPU) CODE
// ===================================================================

bool is_cuda_available() {
    int device_count = 0;
    cudaError_t err = cudaGetDeviceCount(&device_count);
    if (err != cudaSuccess) {
        // Clear sticky error state so future CUDA calls do not fail immediately.
        cudaGetLastError();
        return false;
    }
    return device_count > 0;
}

std::vector<double> solve_mpc_cuda(
    const VehicleState& current_state,
    const std::vector<geometry_msgs::msg::PoseStamped>& target_path,
    int N, double DT, double L, double TARGET_V,
    double W_CTE, double W_EYAW, double W_V, 
    double W_STEER, double W_ACCEL, double W_DSTEER, double W_DACCEL,
    double MAX_STEER, double MAX_ACCEL, double MIN_ACCEL,
    int NUM_SAMPLES
) {
    // --- 1. Prepare data on Host ---
    if (target_path.empty() || NUM_SAMPLES <= 0 || N <= 0) {
        return {0.0, 0.0}; // Return zero controls if no path
    }

    // Generate random samples on CPU
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> steer_dist(-MAX_STEER, MAX_STEER);
    std::uniform_real_distribution<> accel_dist(MIN_ACCEL, MAX_ACCEL);

    std::vector<double> h_steer_samples(NUM_SAMPLES * N);
    std::vector<double> h_accel_samples(NUM_SAMPLES * N);
    for (int i = 0; i < NUM_SAMPLES * N; ++i) {
        h_steer_samples[i] = steer_dist(gen);
        h_accel_samples[i] = accel_dist(gen);
    }

    // Convert target path to a simpler struct for device
    std::vector<PathPoint> h_path(target_path.size());
    for(size_t i = 0; i < target_path.size(); ++i) {
        h_path[i].x = target_path[i].pose.position.x;
        h_path[i].y = target_path[i].pose.position.y;
        h_path[i].yaw = tf2::getYaw(target_path[i].pose.orientation);
    }

    // --- 2. Allocate and Transfer data to Device (GPU) ---
    PathPoint* d_path = nullptr;
    double* d_steer_samples = nullptr;
    double* d_accel_samples = nullptr;
    double* d_costs = nullptr;

    auto cleanup = [&]() {
        if (d_path) {
            cudaFree(d_path);
        }
        if (d_steer_samples) {
            cudaFree(d_steer_samples);
        }
        if (d_accel_samples) {
            cudaFree(d_accel_samples);
        }
        if (d_costs) {
            cudaFree(d_costs);
        }
    };

    if (!check_cuda(cudaMalloc(&d_path, h_path.size() * sizeof(PathPoint)), "cudaMalloc(d_path)")) {
        cleanup();
        return {};
    }
    if (!check_cuda(cudaMalloc(&d_steer_samples, h_steer_samples.size() * sizeof(double)), "cudaMalloc(d_steer_samples)")) {
        cleanup();
        return {};
    }
    if (!check_cuda(cudaMalloc(&d_accel_samples, h_accel_samples.size() * sizeof(double)), "cudaMalloc(d_accel_samples)")) {
        cleanup();
        return {};
    }
    if (!check_cuda(cudaMalloc(&d_costs, NUM_SAMPLES * sizeof(double)), "cudaMalloc(d_costs)")) {
        cleanup();
        return {};
    }

    if (!check_cuda(cudaMemcpy(d_path, h_path.data(), h_path.size() * sizeof(PathPoint), cudaMemcpyHostToDevice), "cudaMemcpy(d_path)")) {
        cleanup();
        return {};
    }
    if (!check_cuda(cudaMemcpy(d_steer_samples, h_steer_samples.data(), h_steer_samples.size() * sizeof(double), cudaMemcpyHostToDevice), "cudaMemcpy(d_steer_samples)")) {
        cleanup();
        return {};
    }
    if (!check_cuda(cudaMemcpy(d_accel_samples, h_accel_samples.data(), h_accel_samples.size() * sizeof(double), cudaMemcpyHostToDevice), "cudaMemcpy(d_accel_samples)")) {
        cleanup();
        return {};
    }

    // --- 3. Launch Kernel ---
    int threads_per_block = 256;
    int blocks_per_grid = (NUM_SAMPLES + threads_per_block - 1) / threads_per_block;

    mpc_cost_kernel<<<blocks_per_grid, threads_per_block>>>(
        current_state, d_path, h_path.size(), d_steer_samples, d_accel_samples, d_costs,
        N, DT, L, TARGET_V, W_CTE, W_EYAW, W_V, W_STEER, W_ACCEL, W_DSTEER, W_DACCEL,
        NUM_SAMPLES
    );

    if (!check_cuda(cudaGetLastError(), "mpc_cost_kernel launch")) {
        cleanup();
        return {};
    }

    // --- 4. Transfer results back to Host and find minimum ---
    std::vector<double> h_costs(NUM_SAMPLES);
    if (!check_cuda(cudaMemcpy(h_costs.data(), d_costs, NUM_SAMPLES * sizeof(double), cudaMemcpyDeviceToHost), "cudaMemcpy(h_costs)")) {
        cleanup();
        return {};
    }

    double min_cost = 1e20;
    int best_sample_idx = 0;
    for (int i = 0; i < NUM_SAMPLES; ++i) {
        if (h_costs[i] < min_cost) {
            min_cost = h_costs[i];
            best_sample_idx = i;
        }
    }

    // --- 5. Cleanup and Return ---
    cleanup();

    // Return the first control action from the best sequence
    return {h_steer_samples[best_sample_idx * N], h_accel_samples[best_sample_idx * N]};
}
