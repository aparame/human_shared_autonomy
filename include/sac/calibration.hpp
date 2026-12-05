#pragma once
// Pure calibration math. No robot I/O here, so all of it is unit-testable.
//
//  1. Pivot (TCP) calibration: find the tool-tip offset in the flange frame.
//  2. Table plane fit: find the table surface in the base frame.
//  3. Workspace bounds: a box (base frame) that the TCP must stay inside.

#include "sac/pose.hpp"

#include <Eigen/Core>

#include <vector>

namespace sac {

// ---------------------------------------------------------------------------
// 1. Pivot calibration
// ---------------------------------------------------------------------------
// The tool tip is held on ONE fixed point in space while the wrist is rotated
// into N different orientations. For every recorded flange pose (R_i, p_i):
//
//      R_i * t + p_i = q          t : unknown TCP offset (flange frame)
//                                 q : unknown fixed point (base frame)
//
// Rearranged:  [ R_i  -I ] [t; q] = -p_i   -> stack all N, solve least squares.
struct PivotResult {
    Eigen::Vector3d tcp_offset;   // t, flange frame [m]
    Eigen::Vector3d pivot_point;  // q, base frame   [m]
    double rms_residual{0.0};     // [m]
    double max_residual{0.0};     // [m]
    // How differently the wrist was oriented, along the WORST direction [deg].
    // Eliminating q gives (R_i - R_mean) t = -(p_i - p_mean); this is
    // sqrt(lambda_min / N) of that system's normal matrix, i.e. roughly the RMS
    // tilt the data contains in its weakest direction. Error in t is about
    // (measurement noise) / spread[rad], so < ~10 deg means a poorly-determined offset.
    double orientation_spread_deg{0.0};
};

PivotResult solvePivotCalibration(const std::vector<Pose>& flange_poses);

// ---------------------------------------------------------------------------
// 2. Table plane
// ---------------------------------------------------------------------------
// Plane stored as  n . x = d  with unit normal n pointing up (+z of base).
struct Plane {
    Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
    double offset{0.0};

    [[nodiscard]] double heightAt(double x, double y) const;      // z on the plane
    [[nodiscard]] double signedDistance(const Eigen::Vector3d& p) const;
    [[nodiscard]] double tiltDeg() const;                          // vs. base xy-plane
};

struct PlaneFitResult {
    Plane plane;
    double rms_residual{0.0};  // [m]
    double max_residual{0.0};  // [m]
};

// Least-squares plane through >= 3 non-collinear points (SVD of centred points).
PlaneFitResult fitPlane(const std::vector<Eigen::Vector3d>& points);

// ---------------------------------------------------------------------------
// 3. Workspace bounds
// ---------------------------------------------------------------------------
struct WorkspaceBounds {
    Eigen::Vector3d min{Eigen::Vector3d::Zero()};
    Eigen::Vector3d max{Eigen::Vector3d::Zero()};

    [[nodiscard]] bool contains(const Eigen::Vector3d& p) const;
    [[nodiscard]] Eigen::Vector3d clamp(const Eigen::Vector3d& p) const;
};

struct WorkspaceParams {
    double xy_margin{0.01};   // shrink recorded x/y extent inward by this much [m]
    double z_margin{0.003};   // keep TCP at least this far above the table [m]
};

// corner_points : TCP positions at the edges of the usable area (>= 3)
// table         : fitted table plane
// z_ceiling     : highest TCP z the task is allowed to use [m]
//
// z_min is the *conservative* floor: the highest point of the (possibly tilted)
// table over the x/y box, plus z_margin. A controller that only checks
// "z >= z_min" can never touch the table anywhere inside the box.
WorkspaceBounds computeWorkspaceBounds(const std::vector<Eigen::Vector3d>& corner_points,
                                       const Plane& table,
                                       double z_ceiling,
                                       const WorkspaceParams& params);

// ---------------------------------------------------------------------------
// 4. Joint envelope (secondary check)
// ---------------------------------------------------------------------------
// Per-joint min/max over every recorded configuration, widened by `pad_rad`.
// Caveat: the TCP box is the primary limit. Joint ranges seen at the corners
// do not strictly bound every pose inside the box (the wrist can need more),
// hence the padding. Use this to catch IK picking a wildly different arm
// configuration (elbow flip, wrist wrap), not as the workspace definition.
struct JointEnvelope {
    std::vector<double> min;
    std::vector<double> max;
    double pad_rad{0.0};

    [[nodiscard]] bool empty() const { return min.empty(); }
    [[nodiscard]] bool contains(const std::vector<double>& q) const;
};

JointEnvelope computeJointEnvelope(const std::vector<std::vector<double>>& configs, double pad_rad);

}  // namespace sac
