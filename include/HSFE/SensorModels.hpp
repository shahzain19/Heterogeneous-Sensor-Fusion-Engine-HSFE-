#pragma once

#include "Types.hpp"

namespace hsfe {

class SensorModels {
public:
    // Radar: [Range, Azimuth, Elevation]
    static Eigen::Vector3d h_radar(const StateVector& x);
    static Eigen::Matrix<double, 3, 6> H_radar(const StateVector& x);

    // EOIR: [Azimuth, Elevation]
    static Eigen::Vector2d h_eoir(const StateVector& x);
    static Eigen::Matrix<double, 2, 6> H_eoir(const StateVector& x);

    // Helper to wrap angles to [-PI, PI]
    static double normalize_angle(double angle);
};

} // namespace hsfe
