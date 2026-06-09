#include "HSFE/EKF.hpp"

namespace hsfe {

EKF::EKF(const StateVector& initial_state, const CovarianceMatrix& initial_covariance)
    : state_(initial_state), covariance_(initial_covariance) {}

void EKF::predict(double dt, double q_tilde) {
    if (dt <= 0.0) return;

    // State Transition Matrix F
    Eigen::Matrix<double, 6, 6> F = Eigen::Matrix<double, 6, 6>::Identity();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;

    // Prediction
    state_ = F * state_;

    // Process Noise Q (White Noise Acceleration Model)
    Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
    double dt2 = dt * dt;
    double dt3 = dt2 * dt;

    // Position-Position blocks
    Q.block<3, 3>(0, 0) = (dt3 / 3.0) * Eigen::Matrix3d::Identity();
    // Position-Velocity blocks
    Q.block<3, 3>(0, 3) = (dt2 / 2.0) * Eigen::Matrix3d::Identity();
    Q.block<3, 3>(3, 0) = (dt2 / 2.0) * Eigen::Matrix3d::Identity();
    // Velocity-Velocity blocks
    Q.block<3, 3>(3, 3) = dt * Eigen::Matrix3d::Identity();

    Q *= q_tilde;

    covariance_ = F * covariance_ * F.transpose() + Q;
}

void EKF::update(const Eigen::VectorXd& z,
                 const std::function<Eigen::VectorXd(const StateVector&)>& h_func,
                 const Eigen::MatrixXd& H,
                 const Eigen::MatrixXd& R) {
    
    // Innovation y = z - h(x)
    Eigen::VectorXd y = z - h_func(state_);

    // For angular measurements (Azimuth, Elevation), we should normalize the innovation
    // if they are in radians. Assuming Az is in [2], El in [3] for Radar, [0], [1] for EOIR.
    // However, h_func should ideally handle this or we handle it here.
    // For now, let's keep it simple and assume small innovations or pre-normalized angles.

    // Innovation Covariance S = H * P * H^T + R
    Eigen::MatrixXd S = H * covariance_ * H.transpose() + R;

    // Kalman Gain K = P * H^T * S^-1
    Eigen::MatrixXd K = covariance_ * H.transpose() * S.inverse();

    // Updated state
    state_ = state_ + K * y;

    // Updated covariance (Joseph form is more stable, but standard form for now)
    // P = (I - KH)P
    Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Identity();
    covariance_ = (I - K * H) * covariance_;
}

} // namespace hsfe
