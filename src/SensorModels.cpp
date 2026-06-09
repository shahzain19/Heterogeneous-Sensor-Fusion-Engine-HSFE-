#include "HSFE/SensorModels.hpp"
#include <cmath>

namespace hsfe {

double SensorModels::normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

Eigen::Vector3d SensorModels::h_radar(const StateVector& x) {
    double px = x(0);
    double py = x(1);
    double pz = x(2);

    double range = std::sqrt(px*px + py*py + pz*pz);
    double az = std::atan2(py, px);
    double el = std::atan2(pz, std::sqrt(px*px + py*py));

    return Eigen::Vector3d(range, az, el);
}

Eigen::Matrix<double, 3, 6> SensorModels::H_radar(const StateVector& x) {
    double px = x(0);
    double py = x(1);
    double pz = x(2);

    double r2 = px*px + py*py + pz*pz;
    double r = std::sqrt(r2);
    double r_xy2 = px*px + py*py;
    double r_xy = std::sqrt(r_xy2);

    Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();

    if (r2 < 1e-6 || r_xy2 < 1e-6) return H; // Avoid singularity

    // dr/dpos
    H(0, 0) = px / r;
    H(0, 1) = py / r;
    H(0, 2) = pz / r;

    // daz/dpos
    H(1, 0) = -py / r_xy2;
    H(1, 1) = px / r_xy2;
    H(1, 2) = 0.0;

    // del/dpos
    H(2, 0) = -(px * pz) / (r2 * r_xy);
    H(2, 1) = -(py * pz) / (r2 * r_xy);
    H(2, 2) = r_xy / r2;

    return H;
}

Eigen::Vector2d SensorModels::h_eoir(const StateVector& x) {
    Eigen::Vector3d full = h_radar(x);
    return Eigen::Vector2d(full(1), full(2)); // Az, El
}

Eigen::Matrix<double, 2, 6> SensorModels::H_eoir(const StateVector& x) {
    Eigen::Matrix<double, 3, 6> full_H = H_radar(x);
    return full_H.block<2, 6>(1, 0); // Second and third rows (Az, El)
}

} // namespace hsfe
