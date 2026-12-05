#pragma once
// Everything the calibration produces, plus save/load to JSON.
// The pick-and-place controller will call loadCalibration() at start-up.

#include "sac/calibration.hpp"

#include <Eigen/Core>

#include <filesystem>
#include <string>
#include <vector>

namespace sac {

struct CalibrationData {
    // Metadata
    std::string robot_ip;
    std::string timestamp;

    // TCP (flange frame). Orientation kept identical to the flange (rotvec 0)
    // unless you deliberately set one.
    Eigen::Vector3d tcp_offset{Eigen::Vector3d::Zero()};
    Eigen::Vector3d tcp_rotvec{Eigen::Vector3d::Zero()};
    double tcp_rms_residual{0.0};

    // Table
    Plane table;
    double table_rms_residual{0.0};

    // Safety
    WorkspaceParams params;
    WorkspaceBounds workspace;   // workspace.min.z() is the minimum TCP height

    // Secondary joint-space check (see calibration.hpp caveat).
    JointEnvelope joint_envelope;

    // Raw recorded points, kept so the fit can be redone offline.
    std::vector<Eigen::Vector3d> table_points;
    std::vector<Eigen::Vector3d> boundary_points;
    // Joint angles [rad] at every recorded table / boundary / ceiling point.
    std::vector<std::vector<double>> recorded_joints;

    [[nodiscard]] double minTcpZ() const { return workspace.min.z(); }
};

void saveCalibration(const CalibrationData& data, const std::filesystem::path& path);
CalibrationData loadCalibration(const std::filesystem::path& path);

}  // namespace sac
