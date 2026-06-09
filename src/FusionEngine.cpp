#include "HSFE/FusionEngine.hpp"

namespace hsfe {

FusionEngine::FusionEngine(const StateVector& x0, const CovarianceMatrix& P0)
    : ekf_(x0, P0), last_timestamp_(-1.0), q_tilde_(0.1) {
    
    R_radar_ = Eigen::Matrix3d::Zero();
    R_radar_(0, 0) = 100.0;
    R_radar_(1, 1) = 0.001;
    R_radar_(2, 2) = 0.001;

    R_eoir_ = Eigen::Matrix2d::Zero();
    R_eoir_(0, 0) = 0.0001;
    R_eoir_(1, 1) = 0.0001;
}

void FusionEngine::addObservation(const Observation& obs) {
    std::lock_guard<std::mutex> lock(mutex_);
    observations_.push(obs);
}

void FusionEngine::process() {
    std::lock_guard<std::mutex> lock(mutex_);
    while (!observations_.empty()) {
        Observation obs = observations_.top();
        observations_.pop();

        if (last_timestamp_ < 0) {
            last_timestamp_ = obs.timestamp;
            updateEKF(obs);
            continue;
        }

        double dt = obs.timestamp - last_timestamp_;
        if (dt > 0) {
            ekf_.predict(dt, q_tilde_);
            last_timestamp_ = obs.timestamp;
        }

        updateEKF(obs);
    }
}

StateVector FusionEngine::getState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ekf_.getState();
}

CovarianceMatrix FusionEngine::getCovariance() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ekf_.getCovariance();
}

void FusionEngine::updateEKF(const Observation& obs) {
    if (obs.type == Observation::Type::RADAR) {
        ekf_.update(obs.data, 
                    SensorModels::h_radar, 
                    SensorModels::H_radar(ekf_.getState()), 
                    R_radar_);
    } else {
        ekf_.update(obs.data, 
                    SensorModels::h_eoir, 
                    SensorModels::H_eoir(ekf_.getState()), 
                    R_eoir_);
    }
}

} // namespace hsfe
