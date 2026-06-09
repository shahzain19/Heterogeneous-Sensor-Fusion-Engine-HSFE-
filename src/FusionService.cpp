#include "HSFE/FusionEngine.hpp"
#include "HSFE/Network.hpp"
#include "HSFE/Protocol.hpp"
#include <iostream>
#include <thread>
#include <atomic>
#include <iomanip>

using namespace hsfe;

std::atomic<bool> running(true);

void listener_thread(FusionEngine* engine, int port) {
    try {
        UDPServer server(port);
        std::cout << "[FusionService] Listening on port " << port << "..." << std::endl;

        while (running) {
            SensorPacket packet;
            int n = server.receive(&packet, sizeof(packet));
            if (n == sizeof(packet)) {
                Observation obs;
                obs.timestamp = packet.timestamp;
                
                if (packet.sensor_type == SensorType::RADAR) {
                    obs.type = Observation::Type::RADAR;
                    obs.data = Eigen::Vector3d(packet.data[0], packet.data[1], packet.data[2]);
                } else {
                    obs.type = Observation::Type::EOIR;
                    obs.data = Eigen::Vector2d(packet.data[0], packet.data[1]);
                }

                engine->addObservation(obs);
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "[FusionService] Listener Error: " << e.what() << std::endl;
        running = false;
    }
}

int main() {
    // Initial state estimate
    StateVector x0;
    x0 << 1000, 1000, 500, -50, 20, 0;
    CovarianceMatrix P0 = CovarianceMatrix::Identity() * 100.0;

    FusionEngine engine(x0, P0);
    UDPClient broadcaster("127.0.0.1", 5006);

    std::thread listener(listener_thread, &engine, 5005);

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "--- Networked Heterogeneous Fusion Service ---" << std::endl;
    std::cout << "Target track initialized. Broadcasting fused COP to Port 5006..." << std::endl;

    while (running) {
        engine.process();
        
        StateVector state = engine.getState();
        CovarianceMatrix cov = engine.getCovariance();

        // Broadcast Track
        TrackPacket tp;
        tp.x = state(0); tp.y = state(1); tp.z = state(2);
        tp.vx = state(3); tp.vy = state(4); tp.vz = state(5);
        tp.pos_variance = cov.block<3, 3>(0, 0).trace();
        
        broadcaster.send(&tp, sizeof(tp));

        std::cout << "\r[Track] Pos: (" << state(0) << ", " << state(1) << ", " << state(2) 
                  << ") Var: " << tp.pos_variance << "      " << std::flush;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 10 Hz Update
    }

    if (listener.joinable()) listener.join();

    return 0;
}
