#include "HSFE/FusionEngine.hpp"
#include <iostream>

int main() {
    using namespace hsfe;

    // Initial state estimate
    StateVector x0;
    x0 << 1000, 1000, 500, -50, 20, 0;

    CovarianceMatrix P0 = CovarianceMatrix::Identity() * 100.0;

    FusionEngine engine(x0, P0);

    std::cout << "--- Heterogeneous Sensor Fusion Engine ---" << std::endl;
    std::cout << "Initial State: " << engine.getState().transpose() << std::endl;

    // Add a Radar observation
    Observation obs1;
    obs1.type = Observation::Type::RADAR;
    obs1.timestamp = 0.0;
    obs1.data = Eigen::Vector3d(1500, 0.785, 0.33); // R, Az, El
    engine.addObservation(obs1);

    // Add an EOIR observation at a later time
    Observation obs2;
    obs2.type = Observation::Type::EOIR;
    obs2.timestamp = 0.1;
    obs2.data = Eigen::Vector2d(0.79, 0.34); // Az, El
    engine.addObservation(obs2);

    engine.process();

    std::cout << "Fused State after 0.1s: " << engine.getState().transpose() << std::endl;

    return 0;
}
