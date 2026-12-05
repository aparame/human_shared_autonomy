#include "sac/pose.hpp"

#include <stdexcept>

namespace sac {

Eigen::Matrix3d rotvecToMatrix(const Eigen::Vector3d& rotvec) {
    const double angle = rotvec.norm();
    if (angle < 1e-12) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, rotvec / angle).toRotationMatrix();
}

Eigen::Vector3d matrixToRotvec(const Eigen::Matrix3d& R) {
    const Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
}

Pose Pose::fromUr(const std::vector<double>& v) {
    if (v.size() != 6) {
        throw std::invalid_argument("Pose::fromUr expects 6 values [x y z rx ry rz]");
    }
    Pose p;
    p.position = Eigen::Vector3d(v[0], v[1], v[2]);
    p.rotation = rotvecToMatrix(Eigen::Vector3d(v[3], v[4], v[5]));
    return p;
}

std::vector<double> Pose::toUr() const {
    const Eigen::Vector3d rv = matrixToRotvec(rotation);
    return {position.x(), position.y(), position.z(), rv.x(), rv.y(), rv.z()};
}

Pose Pose::operator*(const Pose& other) const {
    Pose out;
    out.rotation = rotation * other.rotation;
    out.position = rotation * other.position + position;
    return out;
}

}  // namespace sac
