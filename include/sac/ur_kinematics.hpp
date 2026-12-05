#pragma once
// UR5 forward / analytic inverse kinematics (nominal DH parameters).
//
// Frames: "base" is the UR controller's base frame (the one RTDE poses and
// calibration.json use); "flange" is the tool flange (TCP offset zero).
// The nominal model matched this robot's controller to < 1 mm on the
// calibration points (see tests/test_pick_place.cpp).

#include "sac/pose.hpp"

#include <array>
#include <optional>
#include <vector>

namespace sac {

using Joints = std::array<double, 6>;

struct UrDh {
    // UR5 (CB-series) nominal parameters.
    double d1{0.089159}, a2{-0.425}, a3{-0.39225}, d4{0.10915}, d5{0.09465}, d6{0.0823};
};

class UrKinematics {
public:
    explicit UrKinematics(UrDh dh = {}) : dh_(dh) {}

    [[nodiscard]] Pose flange(const Joints& q) const;
    // Every analytic solution (up to 8), each angle in (-pi, pi].
    [[nodiscard]] std::vector<Joints> inverseAll(const Pose& flange) const;
    // The solution closest to `seed`, with each angle shifted by 2*pi
    // multiples to be nearest the seed (UR joints span +-2*pi).
    [[nodiscard]] std::optional<Joints> inverse(const Pose& flange, const Joints& seed) const;

    [[nodiscard]] const UrDh& dh() const { return dh_; }

private:
    UrDh dh_;
};

Joints toJoints(const std::vector<double>& v);
std::vector<double> toVector(const Joints& q);
double maxAbsDiff(const Joints& a, const Joints& b);

}  // namespace sac
