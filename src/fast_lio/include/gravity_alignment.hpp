#ifndef QBOTIX_GRAVITY_ALIGNMENT_HPP
#define QBOTIX_GRAVITY_ALIGNMENT_HPP
#include <Eigen/Geometry>
#include <stdexcept>
inline Eigen::Quaterniond gravityAlignedRotation(const Eigen::Vector3d & stationary_acceleration) {
    if (!stationary_acceleration.allFinite() || stationary_acceleration.norm() < 0.1) {
        throw std::runtime_error("Invalid stationary IMU acceleration during gravity alignment");
    }
    // Specific force points up at rest. Yaw remains unobservable and must not be called north.
    return Eigen::Quaterniond::FromTwoVectors(stationary_acceleration.normalized(), Eigen::Vector3d::UnitZ());
}
#endif
