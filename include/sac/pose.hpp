#pragma once
// Rigid-body pose utilities.
//
// The UR controller (and therefore RTDE) represents a pose as
//   [x, y, z, rx, ry, rz]
// where (x, y, z) is in metres in the robot base frame and (rx, ry, rz) is a
// rotation vector (axis * angle, radians). Internally we use a rotation
// matrix, because chaining transforms and solving least-squares problems is
// far cleaner with matrices than with rotation vectors.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <vector>

namespace sac {

Eigen::Matrix3d rotvecToMatrix(const Eigen::Vector3d& rotvec);
Eigen::Vector3d matrixToRotvec(const Eigen::Matrix3d& R);

struct Pose {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};

    // Convert from / to the UR 6-vector convention.
    static Pose fromUr(const std::vector<double>& v);
    [[nodiscard]] std::vector<double> toUr() const;

    // Composition: (this * other) maps a point first through `other`, then `this`.
    [[nodiscard]] Pose operator*(const Pose& other) const;

    [[nodiscard]] Pose inverse() const {
        Pose inv;
        inv.rotation = rotation.transpose();
        inv.position = -(inv.rotation * position);
        return inv;
    }

    [[nodiscard]] Eigen::Vector3d transformPoint(const Eigen::Vector3d& p) const {
        return rotation * p + position;
    }
};

}  // namespace sac
