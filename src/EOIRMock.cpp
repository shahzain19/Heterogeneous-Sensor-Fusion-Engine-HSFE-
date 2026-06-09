#include "HSFE/Network.hpp"
#include "HSFE/Protocol.hpp"
#include "HSFE/SensorModels.hpp"
#include <iostream>
#include <chrono>
#include <random>
#include <thread>

using namespace hsfe;

int main() {
    UDPClient client("127.0.0.1", 5005);
    
    std::mt19937 gen(456);
    std::normal_distribution<double> dist_angle(0.0, 0.001);

    // Simulated target path
    StateVector x_gt;
    x_gt << 1000, 1000, 500, -50, 20, 0;

    double t = 0.0;
    double dt = 0.033; // ~30 Hz

    std::cout << "[EOIRMock] Starting transmission to localhost:5005..." << std::endl;

    while (true) {
        // Move GT
        x_gt.head<3>() += x_gt.tail<3>() * dt;

        Eigen::Vector2d z = SensorModels::h_eoir(x_gt);
        z(0) += dist_angle(gen);
        z(1) += dist_angle(gen);

        SensorPacket packet;
        packet.sensor_type = SensorType::EOIR;
        packet.timestamp = t;
        packet.data[0] = z(0);
        packet.data[1] = z(1);
        packet.data[2] = 0.0; // Unused

        client.send(&packet, sizeof(packet));

        t += dt;
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }

    return 0;
}
