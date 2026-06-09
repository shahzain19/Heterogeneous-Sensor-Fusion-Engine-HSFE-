#pragma once

#include "EKF.hpp"
#include "SensorModels.hpp"
#include <queue>
#include <mutex>
#include <vector>

namespace hsfe {

class FusionEngine {
public:
    FusionEngine(const StateVector& x0, const CovarianceMatrix& P0);

    void addObservation(const Observation& obs);
    void process();

    StateVector getState() const;
    CovarianceMatrix getCovariance() const;

    void setProcessNoise(double q_tilde) { q_tilde_ = q_tilde; }
    void setRadarNoise(const Eigen::Matrix3d& R) { R_radar_ = R; }
    void setEOIRNoise(const Eigen::Matrix2d& R) { R_eoir_ = R; }

private:
    void updateEKF(const Observation& obs);

    struct CompareObservation {
        bool operator()(const Observation& a, const Observation& b) {
            return a.timestamp > b.timestamp;
        }
    };

    EKF ekf_;
    double last_timestamp_;
    double q_tilde_;
    Eigen::Matrix3d R_radar_;
    Eigen::Matrix2d R_eoir_;

    std::priority_queue<Observation, std::vector<Observation>, CompareObservation> observations_;
    mutable std::mutex mutex_;
};

} // namespace hsfe
