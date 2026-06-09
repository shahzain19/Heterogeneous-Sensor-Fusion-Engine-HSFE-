#include "HSFE/FusionEngine.hpp"
#include <iostream>
#include <vector>
#include <random>
#include <cmath>
#include <iomanip>

using namespace hsfe;

struct GroundTruth {
    double t;
    StateVector state;
};

int main() {
    // 1. Simulation Parameters
    const double dt_sim = 0.01;      // 100 Hz simulation clock
    const double duration = 10.0;    // 10 seconds
    const double radar_freq = 10.0;  // 10 Hz Radar
    const double eoir_freq = 30.0;   // 30 Hz EOIR

    // 2. Ground Truth Trajectory (Linear Motion)
    StateVector x_gt;
    x_gt << 2000, 1500, 1000, -100, 50, -10; // Initial pos and vel

    std::vector<GroundTruth> history;
    
    // 3. Noise Generation
    std::mt19937 gen(42);
    std::normal_distribution<double> dist_range(0.0, 10.0); // 10m range noise
    std::normal_distribution<double> dist_angle(0.0, 0.01); // 0.01 rad (0.5 deg) angle noise

    // 4. Initialize Engine
    StateVector x0 = x_gt; // Start with perfect knowledge
    x0(0) += 50.0; // Add some initial error
    CovarianceMatrix P0 = CovarianceMatrix::Identity() * 100.0;
    FusionEngine engine(x0, P0);

    double next_radar_time = 0.0;
    double next_eoir_time = 0.0;

    double total_sq_error_pos = 0.0;
    int samples = 0;

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Time | GT_X | Est_X | GT_Y | Est_Y | GT_Z | Est_Z | Error" << std::endl;
    std::cout << "------------------------------------------------------------" << std::endl;

    for (double t = 0.0; t <= duration; t += dt_sim) {
        // Update Ground Truth
        x_gt.head<3>() += x_gt.tail<3>() * dt_sim;

        // Generate Radar Observation
        if (t >= next_radar_time) {
            Eigen::Vector3d z = SensorModels::h_radar(x_gt);
            z(0) += dist_range(gen);
            z(1) += dist_angle(gen);
            z(2) += dist_angle(gen);

            Observation obs;
            obs.type = Observation::Type::RADAR;
            obs.timestamp = t;
            obs.data = z;
            engine.addObservation(obs);
            next_radar_time += 1.0 / radar_freq;
        }

        // Generate EOIR Observation
        if (t >= next_eoir_time) {
            Eigen::Vector2d z = SensorModels::h_eoir(x_gt);
            z(0) += dist_angle(gen);
            z(1) += dist_angle(gen);

            Observation obs;
            obs.type = Observation::Type::EOIR;
            obs.timestamp = t;
            obs.data = z;
            engine.addObservation(obs);
            next_eoir_time += 1.0 / eoir_freq;
        }

        // Process Engine
        engine.process();

        // Calculate Error
        StateVector est = engine.getState();
        double error = (est.head<3>() - x_gt.head<3>()).norm();
        total_sq_error_pos += error * error;
        samples++;

        if (std::fmod(t, 1.0) < 0.001) {
            std::cout << t << " | " 
                      << x_gt(0) << " | " << est(0) << " | "
                      << x_gt(1) << " | " << est(1) << " | "
                      << x_gt(2) << " | " << est(2) << " | "
                      << error << std::endl;
        }
    }

    double rmse = std::sqrt(total_sq_error_pos / samples);
    std::cout << "------------------------------------------------------------" << std::endl;
    std::cout << "Final Position RMSE: " << rmse << " meters" << std::endl;

    if (rmse < 15.0) {
        std::cout << "Verification SUCCESS: RMSE within acceptable bounds." << std::endl;
    } else {
        std::cout << "Verification FAILURE: RMSE too high." << std::endl;
        return 1;
    }

    return 0;
}
