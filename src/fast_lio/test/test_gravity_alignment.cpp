#include <cassert>
#include <cmath>
#include "gravity_alignment.hpp"
int main() {
    const double pitch = 0.523599;
    const Eigen::Vector3d acceleration(-std::sin(pitch), 0, std::cos(pitch));
    const auto rotation = gravityAlignedRotation(acceleration);
    assert((rotation * acceleration - Eigen::Vector3d::UnitZ()).norm() < 1e-9);
    assert((rotation * (acceleration * 9.80665) + Eigen::Vector3d(0, 0, -9.80665)).norm() < 1e-9);
    assert(std::abs(Eigen::AngleAxisd(rotation).angle() - pitch) < 1e-9);
    bool rejected = false;
    try {gravityAlignedRotation(Eigen::Vector3d::Zero());} catch (const std::runtime_error &) {rejected = true;}
    assert(rejected);
}
