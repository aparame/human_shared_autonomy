// Self-contained tests for the calibration math (no framework needed).
#include "sac/calibration.hpp"
#include "sac/calibration_io.hpp"
#include "sac/pose.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <random>

namespace {

int g_failures = 0;

void check(bool cond, const char* what) {
    std::printf("[%s] %s\n", cond ? " OK " : "FAIL", what);
    if (!cond) ++g_failures;
}

void testRotvecRoundTrip() {
    const std::vector<double> ur{0.1, -0.2, 0.3, 2.2, -1.1, 0.4};
    const auto back = sac::Pose::fromUr(ur).toUr();
    double err = 0;
    for (int i = 0; i < 6; ++i) err = std::max(err, std::abs(ur[i] - back[i]));
    check(err < 1e-9, "rotation vector <-> matrix round trip");
}

void testPivot() {
    std::mt19937 rng(1);
    std::normal_distribution<double> n(0.0, 1e-4);
    std::uniform_real_distribution<double> u(-0.6, 0.6);
    const Eigen::Vector3d t_true(0.002, -0.001, 0.172), q_true(0.4, 0.1, 0.02);

    std::vector<sac::Pose> poses;
    for (int i = 0; i < 8; ++i) {
        sac::Pose p;
        p.rotation = sac::rotvecToMatrix({M_PI + u(rng), u(rng), u(rng)});
        p.position = q_true - p.rotation * t_true + Eigen::Vector3d(n(rng), n(rng), n(rng));
        poses.push_back(p);
    }
    const auto r = sac::solvePivotCalibration(poses);
    check((r.tcp_offset - t_true).norm() < 1e-3, "pivot recovers TCP offset within 1 mm");
    check((r.pivot_point - q_true).norm() < 1e-3, "pivot recovers pivot point within 1 mm");
    check(r.orientation_spread_deg > 10.0, "pivot orientation spread is healthy with diverse poses");

    // Degenerate: identical orientations -> spread collapses to 0.
    std::vector<sac::Pose> same(5, poses.front());
    check(sac::solvePivotCalibration(same).orientation_spread_deg < 1e-3, "pivot flags identical orientations");
}

void testPlaneAndBounds() {
    const Eigen::Vector3d n_true = Eigen::Vector3d(0.01, 0.0, 1.0).normalized();
    sac::Plane truth{n_true, -0.01};
    std::vector<Eigen::Vector3d> pts;
    for (double x : {0.3, 0.5, 0.7})
        for (double y : {-0.3, 0.0, 0.3}) pts.emplace_back(x, y, truth.heightAt(x, y));

    const auto fit = sac::fitPlane(pts);
    check(std::abs(fit.plane.heightAt(0.5, 0.0) - truth.heightAt(0.5, 0.0)) < 1e-9, "plane height matches");
    check(fit.plane.normal.z() > 0, "plane normal points up");

    const std::vector<Eigen::Vector3d> corners{{0.3, -0.3, 0.05}, {0.7, -0.3, 0.05},
                                               {0.7, 0.3, 0.05}, {0.3, 0.3, 0.05}};
    const sac::WorkspaceParams wp{0.01, 0.003};
    const auto wb = sac::computeWorkspaceBounds(corners, fit.plane, 0.4, wp);
    // Normal tilts toward +x, so the table is LOWER at high x; peak is at x = 0.31.
    const double expected_floor = truth.heightAt(0.31, 0.0) + 0.003;
    check(std::abs(wb.min.z() - expected_floor) < 1e-9, "min z = highest table corner + margin");
    check(std::abs(wb.min.x() - 0.31) < 1e-12 && std::abs(wb.max.y() - 0.29) < 1e-12, "xy margin applied");
    check(!wb.contains({0.5, 0.0, expected_floor - 1e-3}), "point below floor is rejected");

    std::vector<Eigen::Vector3d> line{{0, 0, 0}, {1, 0, 0}, {2, 0, 0}};
    bool threw = false;
    try { sac::fitPlane(line); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "collinear plane points are rejected");
}

void testPoseInverseAndJoints() {
    const auto P = sac::Pose::fromUr({0.3, -0.1, 0.2, 0.4, 2.9, -0.2});
    const auto I = P * P.inverse();
    check(I.position.norm() < 1e-12 && (I.rotation - Eigen::Matrix3d::Identity()).norm() < 1e-12,
          "pose * inverse = identity");

    const auto env = sac::computeJointEnvelope({{0.0, -1.0}, {0.5, -2.0}}, 0.1);
    check(std::abs(env.min[0] + 0.1) < 1e-12 && std::abs(env.max[1] + 0.9) < 1e-12, "joint envelope padded");
    check(env.contains({0.2, -1.5}) && !env.contains({0.7, -1.5}), "joint envelope membership");
}

void testJsonRoundTrip() {
    sac::CalibrationData d;
    d.robot_ip = "10.0.0.2";
    d.tcp_offset = {0.0, 0.0, 0.17};
    d.table = {Eigen::Vector3d::UnitZ(), -0.005};
    d.workspace.min = {0.3, -0.3, -0.002};
    d.workspace.max = {0.7, 0.3, 0.4};
    d.table_points = {{0.3, 0.1, -0.005}};
    d.recorded_joints = {{0.1, -1.2, 1.3, -1.6, -1.57, 0.0}};
    d.joint_envelope = sac::computeJointEnvelope(d.recorded_joints, 0.17);
    const auto path = std::filesystem::temp_directory_path() / "sac_calib_test.json";
    sac::saveCalibration(d, path);
    const auto e = sac::loadCalibration(path);
    check(e.robot_ip == d.robot_ip && (e.tcp_offset - d.tcp_offset).norm() < 1e-12 &&
              std::abs(e.minTcpZ() - d.minTcpZ()) < 1e-12 && e.table_points.size() == 1 &&
              e.recorded_joints.size() == 1 && e.joint_envelope.max.size() == 6,
          "JSON save/load round trip");
}

}  // namespace

int main() {
    testRotvecRoundTrip();
    testPivot();
    testPlaneAndBounds();
    testPoseInverseAndJoints();
    testJsonRoundTrip();
    std::printf("\n%s (%d failure%s)\n", g_failures ? "FAILED" : "ALL PASSED", g_failures,
                g_failures == 1 ? "" : "s");
    return g_failures ? 1 : 0;
}
