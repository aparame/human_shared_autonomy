#include "sac/sim_robot.hpp"

#include <cmath>
#include <stdexcept>

namespace sac {
namespace {

Eigen::Matrix3d toolDown(double yaw) {
    // Tool z-axis pointing at the table, rotated about world z by `yaw`.
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

}  // namespace

SimRobot::SimRobot(bool scripted, SimTruth truth, unsigned seed)
    : scripted_(scripted), truth_(std::move(truth)), rng_(seed) {
    // Practice mode: jog targets are built from the measured pose, so keep
    // the simulated noise near a real UR's (~0.02 mm) to avoid visible drift.
    if (!scripted_) truth_.noise_m = 2e-5;
    placeTcpAt({0.45, 0.0, 0.30}, toolDown(0.0));
}

void SimRobot::placeTcpAt(const Eigen::Vector3d& tcp_world, const Eigen::Matrix3d& R) {
    flange_.rotation = R;
    flange_.position = tcp_world - R * truth_.tcp_offset;
}

Pose SimRobot::tcpPose() {
    std::normal_distribution<double> n(0.0, truth_.noise_m);
    Pose p = flange_ * tcp_set_;
    p.position += Eigen::Vector3d(n(rng_), n(rng_), n(rng_));
    return p;
}

std::vector<double> SimRobot::jointPositions() {
    // Not real UR5 kinematics: a smooth stand-in so joint bookkeeping can be tested.
    const Eigen::Vector3d& p = flange_.position;
    const Eigen::Vector3d rv = matrixToRotvec(flange_.rotation);
    return {std::atan2(p.y(), p.x()), -1.2 + p.z(), 1.5 - std::hypot(p.x(), p.y()),
            -1.57 + rv.x(), -1.57 + rv.y(), rv.z()};
}

bool SimRobot::waitUntilStill(double /*timeout_s*/) {
    if (!scripted_) return true;
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const auto& t = truth_;
    const int i = index_++;

    switch (phase_) {
        case CalibPhase::Pivot: {
            // Tilt 20-35 deg about an axis that changes IN THE TOOL FRAME each
            // time, with an independent yaw. (Tilting about the same tool-frame
            // axis while only spinning the yaw traces a cone, which leaves one
            // direction of the offset unobservable.)
            const double phi = 2.0 * M_PI * i / 6.0;
            const double yaw = 2.0 * M_PI * u(rng_);
            const double tilt = (20.0 + 15.0 * u(rng_)) * M_PI / 180.0;
            const Eigen::Vector3d axis_tool(std::cos(phi), std::sin(phi), 0.0);
            const Eigen::Matrix3d R = toolDown(yaw) * Eigen::AngleAxisd(tilt, axis_tool);
            placeTcpAt(t.pivot_point, R);
            break;
        }
        case CalibPhase::Table: {
            const double x = t.area_min.x() + (t.area_max.x() - t.area_min.x()) * u(rng_);
            const double y = t.area_min.y() + (t.area_max.y() - t.area_min.y()) * u(rng_);
            placeTcpAt({x, y, t.table.heightAt(x, y)}, toolDown(u(rng_)));
            break;
        }
        case CalibPhase::Boundary: {
            const Eigen::Vector2d c[4] = {t.area_min, {t.area_max.x(), t.area_min.y()},
                                          t.area_max, {t.area_min.x(), t.area_max.y()}};
            const auto& xy = c[i % 4];
            placeTcpAt({xy.x(), xy.y(), t.table.heightAt(xy.x(), xy.y()) + 0.05}, toolDown(0.0));
            break;
        }
        case CalibPhase::Ceiling: {
            const Eigen::Vector2d mid = 0.5 * (t.area_min + t.area_max);
            placeTcpAt({mid.x(), mid.y(), t.ceiling_z}, toolDown(0.0));
            break;
        }
        default:
            break;
    }
    return true;
}

void SimRobot::moveLinear(const Pose& target, double /*speed*/, double /*accel*/) {
    if (stopped_) throw std::runtime_error("moveL failed (protective stop)");
    // target is a TCP pose under the configured offset; invert to flange.
    Pose f;
    f.rotation = target.rotation * tcp_set_.rotation.transpose();
    f.position = target.position - f.rotation * tcp_set_.position;
    if (!scripted_) {
        const Eigen::Vector3d tip = f.transformPoint(truth_.tcp_offset);
        if (tip.z() < truth_.table.heightAt(tip.x(), tip.y()) - press_limit_m) {
            triggerProtectiveStop();  // the arm stops where it is
            throw std::runtime_error("moveL failed (protective stop)");
        }
    }
    flange_ = f;
}

void SimRobot::triggerProtectiveStop() {
    stopped_ = true;
    stopped_at_ = std::chrono::steady_clock::now();
}

std::string SimRobot::fault() {
    if (!stopped_) return "";
    if (std::chrono::steady_clock::now() - stopped_at_ < unlock_after) return "PROTECTIVE STOP";
    return "control script stopped";  // unlocked; control must be restarted
}

bool SimRobot::recover() {
    if (fault() != "control script stopped") return fault().empty();
    stopped_ = false;
    return true;
}

}  // namespace sac
