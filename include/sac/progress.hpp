#pragma once
// Unfinished-calibration autosave. Every recorded (or undone) point is written
// to a small JSON file next to the output, so a protective stop, a crash or
// Q never costs the points already taken: rerun the same command and resume.

#include "sac/pose.hpp"

#include <Eigen/Core>

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace sac {

struct Sample {
    Pose pose;               // TCP pose (base frame) under the TCP active at the time
    std::vector<double> q;   // joint angles [rad]
};

struct CalibProgress {
    std::string robot_ip;
    std::string saved_at;

    // Pivot step: samples taken with the TCP set to `tcp_guess`.
    Eigen::Vector3d tcp_guess{Eigen::Vector3d::Zero()};
    std::vector<Sample> pivot;

    // Set once the pivot step is finished (or a known TCP was given).
    std::optional<Eigen::Vector3d> tcp_offset;
    double tcp_rms_residual{0.0};

    // Measured with the TCP set to `tcp_offset`.
    std::vector<Sample> table;
    bool table_accepted{false};
    std::vector<Sample> boundary;
    std::vector<Sample> ceiling;

    // "TCP done · table 3/5 · boundary 0/4" style summary.
    [[nodiscard]] std::string summary(int table_n, int boundary_n) const;
};

// <out>.json -> <out>.progress.json
std::filesystem::path progressPathFor(const std::filesystem::path& out);

// Atomic (write temp file, then rename), so a crash mid-write can't corrupt it.
void saveProgress(const CalibProgress& p, const std::filesystem::path& path);
CalibProgress loadProgress(const std::filesystem::path& path);

}  // namespace sac
