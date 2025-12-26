#include "mpc_solver.cuh"

#include <Eigen/Dense>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

double normalize_angle(double angle) {
    while (angle > kPi) {
        angle -= 2.0 * kPi;
    }
    while (angle < -kPi) {
        angle += 2.0 * kPi;
    }
    return angle;
}

struct ReferencePoint {
    Eigen::Vector4d state;   // x, y, yaw, v
    Eigen::Vector2d input;   // delta, accel
};

Eigen::VectorXd solve_box_qp_admm(
    const Eigen::MatrixXd& H,
    const Eigen::VectorXd& g,
    const Eigen::VectorXd& lower,
    const Eigen::VectorXd& upper,
    int max_iterations = 50,
    double rho = 1.0,
    double abs_tol = 1e-3,
    double rel_tol = 1e-3
) {
    const int dim = static_cast<int>(g.size());

    Eigen::MatrixXd K = H + rho * Eigen::MatrixXd::Identity(dim, dim);
    Eigen::LLT<Eigen::MatrixXd> llt(K);
    if (llt.info() != Eigen::Success) {
        return Eigen::VectorXd();
    }

    Eigen::VectorXd z = Eigen::VectorXd::Zero(dim);
    Eigen::VectorXd y = Eigen::VectorXd::Zero(dim);
    Eigen::VectorXd lambda = Eigen::VectorXd::Zero(dim);

    for (int iter = 0; iter < max_iterations; ++iter) {
        Eigen::VectorXd rhs = rho * (y - lambda) - g;
        z = llt.solve(rhs);

        Eigen::VectorXd z_plus_lambda = z + lambda;
        for (int i = 0; i < dim; ++i) {
            y[i] = std::clamp(z_plus_lambda[i], lower[i], upper[i]);
        }

        Eigen::VectorXd z_prev = z;
        lambda = lambda + z - y;

        Eigen::VectorXd primal_residual = z - y;
        Eigen::VectorXd dual_residual = rho * (y - z_prev);

        double pri_norm = primal_residual.norm();
        double dual_norm = dual_residual.norm();
        double eps_pri = std::sqrt(static_cast<double>(dim)) * abs_tol + rel_tol * std::max(z.norm(), y.norm());
        double eps_dual = std::sqrt(static_cast<double>(dim)) * abs_tol + rel_tol * (rho * lambda).norm();

        if (pri_norm <= eps_pri && dual_norm <= eps_dual) {
            break;
        }
    }

    return y;
}

ReferencePoint build_reference_point(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::PoseStamped* next_pose,
    double target_speed,
    double wheelbase,
    double max_steer
) {
    ReferencePoint ref;
    ref.state(0) = pose.pose.position.x;
    ref.state(1) = pose.pose.position.y;
    ref.state(2) = tf2::getYaw(pose.pose.orientation);
    ref.state(3) = target_speed;

    double delta_ref = 0.0;
    if (next_pose != nullptr) {
        double yaw_curr = ref.state(2);
        double yaw_next = tf2::getYaw(next_pose->pose.orientation);
        double yaw_diff = normalize_angle(yaw_next - yaw_curr);
        double dx = next_pose->pose.position.x - pose.pose.position.x;
        double dy = next_pose->pose.position.y - pose.pose.position.y;
        double ds = std::hypot(dx, dy);
        if (ds > 1e-3) {
            double curvature = yaw_diff / ds;
            delta_ref = std::atan(wheelbase * curvature);
        }
    }
    delta_ref = std::clamp(delta_ref, -max_steer, max_steer);
    ref.input(0) = delta_ref;
    ref.input(1) = 0.0; // assume steady speed target
    return ref;
}

} // namespace

std::vector<double> solve_mpc_optimal(
    const VehicleState& current_state,
    const std::vector<geometry_msgs::msg::PoseStamped>& target_path,
    int N, double DT, double L, double TARGET_V,
    double W_CTE, double W_EYAW, double W_V,
    double W_STEER, double W_ACCEL, double W_DSTEER, double W_DACCEL,
    double MAX_STEER, double MAX_ACCEL, double MIN_ACCEL,
    double MAX_SPEED
) {
    if (target_path.empty() || N <= 0) {
        return {0.0, 0.0};
    }

    const double target_speed = std::clamp(TARGET_V, 0.0, MAX_SPEED);
    const int state_dim = 4;
    const int input_dim = 2;

    // Find the closest path index to the current state
    int nearest_idx = 0;
    double min_dist_sq = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(target_path.size()); ++i) {
        double dx = target_path[i].pose.position.x - current_state.x;
        double dy = target_path[i].pose.position.y - current_state.y;
        double dist_sq = dx * dx + dy * dy;
        if (dist_sq < min_dist_sq) {
            min_dist_sq = dist_sq;
            nearest_idx = i;
        }
    }

    std::vector<ReferencePoint> references;
    references.reserve(static_cast<size_t>(N) + 1);
    for (int k = 0; k <= N; ++k) {
        int idx = std::min(nearest_idx + k, static_cast<int>(target_path.size()) - 1);
        const geometry_msgs::msg::PoseStamped* next_pose = nullptr;
        if (idx + 1 < static_cast<int>(target_path.size())) {
            next_pose = &target_path[idx + 1];
        }
        references.push_back(build_reference_point(target_path[idx], next_pose, target_speed, L, MAX_STEER));
    }

    // Prepare linearized model matrices
    std::vector<Eigen::Matrix4d> A_list(static_cast<size_t>(N));
    std::vector<Eigen::Matrix<double, 4, 2>> B_list(static_cast<size_t>(N));
    std::vector<Eigen::Vector4d> c_list(static_cast<size_t>(N));

    for (int k = 0; k < N; ++k) {
        const auto& ref = references[static_cast<size_t>(k)];
        const auto& ref_next = references[static_cast<size_t>(k + 1)];

        double yaw_ref = ref.state(2);
        double v_ref = ref.state(3);
        double delta_ref = ref.input(0);
        double accel_ref = ref.input(1);

        double cos_yaw = std::cos(yaw_ref);
        double sin_yaw = std::sin(yaw_ref);
        double tan_delta = std::tan(delta_ref);
        double cos_delta_sq = std::cos(delta_ref);
        cos_delta_sq *= cos_delta_sq;
        cos_delta_sq = std::max(cos_delta_sq, 1e-6);

        // Continuous-time partial derivatives
        Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
        A(0, 2) += -v_ref * sin_yaw * DT;
        A(0, 3) += cos_yaw * DT;
        A(1, 2) += v_ref * cos_yaw * DT;
        A(1, 3) += sin_yaw * DT;
        A(2, 3) += (DT / L) * tan_delta;

        Eigen::Matrix<double, 4, 2> B = Eigen::Matrix<double, 4, 2>::Zero();
        B(2, 0) = (DT * v_ref / L) / cos_delta_sq;
        B(3, 1) = DT;

        // Affine term capturing linearization mismatch
        Eigen::Vector4d f_ref;
        f_ref << v_ref * cos_yaw, v_ref * sin_yaw, (v_ref / L) * tan_delta, accel_ref;

        Eigen::Vector4d predicted = ref.state + DT * f_ref;
        Eigen::Vector4d c = predicted - ref_next.state;
        c(2) = normalize_angle(predicted(2) - ref_next.state(2));

        A_list[static_cast<size_t>(k)] = A;
        B_list[static_cast<size_t>(k)] = B;
        c_list[static_cast<size_t>(k)] = c;
    }

    // Build lifted system matrices
    Eigen::MatrixXd Sx = Eigen::MatrixXd::Zero(state_dim * N, state_dim);
    Eigen::MatrixXd Su = Eigen::MatrixXd::Zero(state_dim * N, input_dim * N);
    Eigen::VectorXd sc = Eigen::VectorXd::Zero(state_dim * N);

    Eigen::Matrix4d E_prev = Eigen::Matrix4d::Identity();
    Eigen::Vector4d c_prev = Eigen::Vector4d::Zero();
    std::vector<Eigen::Matrix<double, 4, 2>> F_prev;

    for (int k = 0; k < N; ++k) {
        Eigen::Matrix4d A = A_list[static_cast<size_t>(k)];
        Eigen::Matrix<double, 4, 2> B = B_list[static_cast<size_t>(k)];
        Eigen::Vector4d c = c_list[static_cast<size_t>(k)];

        Eigen::Matrix4d E_curr = A * E_prev;
        Eigen::Vector4d c_curr = A * c_prev + c;

        std::vector<Eigen::Matrix<double, 4, 2>> F_curr(static_cast<size_t>(k) + 1);
        for (int j = 0; j < k; ++j) {
            F_curr[static_cast<size_t>(j)] = A * F_prev[static_cast<size_t>(j)];
        }
        F_curr[static_cast<size_t>(k)] = B;

        Sx.block(k * state_dim, 0, state_dim, state_dim) = E_curr;
        for (int j = 0; j <= k; ++j) {
            Su.block(k * state_dim, j * input_dim, state_dim, input_dim) = F_curr[static_cast<size_t>(j)];
        }
        sc.segment(k * state_dim, state_dim) = c_curr;

        E_prev = E_curr;
        c_prev = c_curr;
        F_prev = std::move(F_curr);
    }

    // Build cost matrices
    Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
    Q(0, 0) = W_CTE;
    Q(1, 1) = W_CTE;
    Q(2, 2) = W_EYAW;
    Q(3, 3) = W_V;

    Eigen::Matrix4d Qf = Q * 5.0; // terminal weight

    Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
    R(0, 0) = W_STEER;
    R(1, 1) = W_ACCEL;

    Eigen::Matrix2d Rd = Eigen::Matrix2d::Zero();
    Rd(0, 0) = W_DSTEER;
    Rd(1, 1) = W_DACCEL;

    Eigen::MatrixXd Qbar = Eigen::MatrixXd::Zero(state_dim * N, state_dim * N);
    for (int k = 0; k < N; ++k) {
        auto block = Q;
        if (k == N - 1) {
            block = Qf;
        }
        Qbar.block(k * state_dim, k * state_dim, state_dim, state_dim) = block;
    }

    Eigen::MatrixXd Rbar = Eigen::MatrixXd::Zero(input_dim * N, input_dim * N);
    for (int k = 0; k < N; ++k) {
        Rbar.block(k * input_dim, k * input_dim, input_dim, input_dim) = R;
    }

    Eigen::MatrixXd D = Eigen::MatrixXd::Zero(input_dim * N, input_dim * N);
    for (int k = 0; k < N; ++k) {
        D.block(k * input_dim, k * input_dim, input_dim, input_dim) = Eigen::Matrix2d::Identity();
        if (k > 0) {
            D.block(k * input_dim, (k - 1) * input_dim, input_dim, input_dim) = -Eigen::Matrix2d::Identity();
        }
    }

    Eigen::MatrixXd Sd = Eigen::MatrixXd::Zero(input_dim * N, input_dim * N);
    for (int k = 0; k < N; ++k) {
        Sd.block(k * input_dim, k * input_dim, input_dim, input_dim) = Rd;
    }

    Eigen::MatrixXd H = Su.transpose() * Qbar * Su + Rbar + D.transpose() * Sd * D;
    H += 1e-4 * Eigen::MatrixXd::Identity(input_dim * N, input_dim * N);

    Eigen::Vector4d x_cur;
    x_cur << current_state.x, current_state.y, current_state.yaw, current_state.v;
    Eigen::Vector4d x_ref0 = references.front().state;
    Eigen::Vector4d delta_x0 = x_cur - x_ref0;
    delta_x0(2) = normalize_angle(delta_x0(2));

    Eigen::VectorXd aff = Sx * delta_x0 + sc;
    Eigen::VectorXd g = Su.transpose() * Qbar * aff;

    Eigen::VectorXd lower = Eigen::VectorXd::Constant(input_dim * N, -std::numeric_limits<double>::infinity());
    Eigen::VectorXd upper = Eigen::VectorXd::Constant(input_dim * N, std::numeric_limits<double>::infinity());

    for (int k = 0; k < N; ++k) {
        const auto& u_ref = references[static_cast<size_t>(k)].input;
        lower[k * input_dim + 0] = -MAX_STEER - u_ref(0);
        upper[k * input_dim + 0] = MAX_STEER - u_ref(0);
        lower[k * input_dim + 1] = MIN_ACCEL - u_ref(1);
        upper[k * input_dim + 1] = MAX_ACCEL - u_ref(1);
    }

    // Solve QP via ADMM
    Eigen::MatrixXd H_qp = 2.0 * H;
    Eigen::VectorXd g_qp = 2.0 * g;

    Eigen::VectorXd delta_u = solve_box_qp_admm(H_qp, g_qp, lower, upper);
    if (delta_u.size() != input_dim * N) {
        return {0.0, 0.0};
    }

    Eigen::Vector2d u0 = references.front().input + delta_u.segment(0, input_dim);
    double steer_cmd = std::clamp(u0(0), -MAX_STEER, MAX_STEER);
    double accel_cmd = std::clamp(u0(1), MIN_ACCEL, MAX_ACCEL);

    return {steer_cmd, accel_cmd};
}
