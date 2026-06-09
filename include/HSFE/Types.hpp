#pragma once

#include <Eigen/Dense>
#include <chrono>

namespace hsfe {

// State Vector: [x, y, z, vx, vy, vz]^T
using StateVector = Eigen::Matrix<double, 6, 1>;
using CovarianceMatrix = Eigen::Matrix<double, 6, 6>;

struct Observation {
    enum class Type {
        RADAR, // [Range, Azimuth, Elevation]
        EOIR   // [Azimuth, Elevation]
    };

    Type type;
    double timestamp; // Seconds
    Eigen::VectorXd data;
};

} // namespace hsfe
