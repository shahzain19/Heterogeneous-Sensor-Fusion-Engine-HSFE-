#pragma once

#include "Types.hpp"

namespace hsfe {

class EKF {
public:
    EKF(const StateVector& initial_state, const CovarianceMatrix& initial_covariance);

    /**
     * @brief Prediction step using a constant velocity kinematic model.
     * @param dt Time step in seconds.
     * @param process_noise_spectral_density Spectral density (q_tilde) for white noise acceleration.
     */
    void predict(double dt, double process_noise_spectral_density);

    /**
     * @brief Update step with a measurement.
     * @param z Measurement vector.
     * @param h_func Measurement function h(x).
     * @param H_jacobian Jacobian matrix H = dh/dx.
     * @param R Measurement noise covariance.
     */
    void update(const Eigen::VectorXd& z,
                const std::function<Eigen::VectorXd(const StateVector&)>& h_func,
                const Eigen::MatrixXd& H_jacobian,
                const Eigen::MatrixXd& R);

    const StateVector& getState() const { return state_; }
    const CovarianceMatrix& getCovariance() const { return covariance_; }

private:
    StateVector state_;
    CovarianceMatrix covariance_;
};

} // namespace hsfe
