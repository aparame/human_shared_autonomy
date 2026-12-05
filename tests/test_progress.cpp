// Tests for progress autosave/resume and protective-stop recovery (no hardware).
#include "sac/progress.hpp"
#include "sac/sim_robot.hpp"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <thread>

namespace {

int g_failures = 0;

void check(bool cond, const char* what) {
    std::printf("[%s] %s\n", cond ? " OK " : "FAIL", what);
    if (!cond) ++g_failures;
}

sac::Sample sample(double x, double y, double z) {
    sac::Sample s;
    s.pose.position = {x, y, z};
    s.pose.rotation = sac::rotvecToMatrix({0.1, -3.0, 0.2});
    s.q = {0.1, -1.2, 1.5, -1.6, -1.5, 0.3};
    return s;
}

void testRoundTrip() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "sac_progress_test";
    fs::create_directories(dir);
    const fs::path path = sac::progressPathFor(dir / "calibration.json");
    check(path.filename() == "calibration.progress.json", "progress file sits next to the output");

    sac::CalibProgress p;
    p.robot_ip = "192.168.1.102";
    p.saved_at = "2026-12-05T10:00:00";
    p.tcp_guess = {0, 0, 0.15};
    p.pivot = {sample(0.4, 0.1, 0.05)};
    p.tcp_offset = Eigen::Vector3d(-0.0005, 0.0021, 0.2155);
    p.tcp_rms_residual = 0.0003;
    p.table = {sample(-0.641, -0.0797, -0.3811), sample(-0.5, -0.2, -0.381)};
    p.boundary = {sample(-0.6, -0.1, -0.33)};
    sac::saveProgress(p, path);

    const auto r = sac::loadProgress(path);
    check(r.robot_ip == p.robot_ip && r.saved_at == p.saved_at, "metadata round-trips");
    check(r.tcp_offset && (*r.tcp_offset - *p.tcp_offset).norm() < 1e-12, "TCP offset round-trips");
    check(r.table.size() == 2 && r.boundary.size() == 1 && r.ceiling.empty() && !r.table_accepted,
          "point counts round-trip");
    check((r.table[0].pose.position - p.table[0].pose.position).norm() < 1e-12 &&
              (r.table[0].pose.rotation - p.table[0].pose.rotation).norm() < 1e-9 && r.table[0].q == p.table[0].q,
          "a table sample round-trips (position, rotation, joints)");
    check(!fs::exists(path.string() + ".tmp"), "no temp file left behind");

    sac::CalibProgress fresh;
    fresh.robot_ip = "sim";
    sac::saveProgress(fresh, path);
    check(!sac::loadProgress(path).tcp_offset, "missing TCP stays missing");
    fs::remove_all(dir);
}

void testSimProtectiveStop() {
    sac::SimRobot robot(/*scripted=*/false);
    robot.unlock_after = std::chrono::milliseconds(100);
    sac::Pose tcp;
    tcp.position = robot.truth().tcp_offset;
    robot.setTcpOffset(tcp);
    check(robot.fault().empty(), "no fault at start");

    sac::Pose target = robot.tcpPose();
    target.position.z() = -0.05;  // well into the table
    bool threw = false;
    try {
        robot.moveLinear(target, 0.01, 0.3);
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw && robot.fault() == "PROTECTIVE STOP", "pressing into the table protective-stops");
    check(robot.tcpPose().position.z() > 0.2, "the arm did not move into the table");
    check(!robot.recover(), "cannot recover before the stop is cleared");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    check(robot.fault() == "control script stopped", "after unlock only the script needs restarting");
    check(robot.recover() && robot.fault().empty(), "recover() restores control");
    target.position.z() = 0.10;
    robot.moveLinear(target, 0.01, 0.3);
    check(std::abs(robot.tcpPose().position.z() - 0.10) < 1e-3, "moves work again after recovery");
}

}  // namespace

int main() {
    testRoundTrip();
    testSimProtectiveStop();
    std::printf("%s (%d failure%s)\n", g_failures ? "FAILED" : "ALL PASSED", g_failures, g_failures == 1 ? "" : "s");
    return g_failures ? 1 : 0;
}
