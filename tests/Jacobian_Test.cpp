#include "HSFE/SensorModels.hpp"
#include <iostream>
#include <cassert>

using namespace hsfe;

void test_radar_jacobian() {
    StateVector x;
    x << 1000, 500, 200, 10, 5, 2;

    Eigen::Matrix<double, 3, 6> H = SensorModels::H_radar(x);
    
    // Finite difference approximation
    double eps = 1e-6;
    Eigen::Matrix<double, 3, 6> H_fd = Eigen::Matrix<double, 3, 6>::Zero();

    for (int i = 0; i < 3; ++i) { // Only pos affects H
        StateVector x_plus = x;
        x_plus(i) += eps;
        Eigen::Vector3d h_plus = SensorModels::h_radar(x_plus);

        StateVector x_minus = x;
        x_minus(i) -= eps;
        Eigen::Vector3d h_minus = SensorModels::h_radar(x_minus);

        H_fd.col(i) = (h_plus - h_minus) / (2.0 * eps);
    }

    double diff = (H - H_fd).norm();
    std::cout << "Radar Jacobian FD diff: " << diff << std::endl;
    assert(diff < 1e-5);
}

int main() {
    std::cout << "Starting Jacobian Tests..." << std::endl;
    test_radar_jacobian();
    std::cout << "Jacobian Tests PASSED!" << std::endl;
    return 0;
}
