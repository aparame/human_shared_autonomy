#pragma once
// A scripted stand-in for the operator + robot. Each waitUntilStill() call is
// "the operator moved the arm to the next sensible spot". Poses come from a
// known ground truth plus noise, so the dry run also tests whether the
// procedure recovers the truth.

#include "sac/calibration.hpp"
#include "sac/robot_interface.hpp"

#include <chrono>
#include <random>

namespace sac {

struct SimTruth {
    Eigen::Vector3d tcp_offset{0.0, 0.0, 0.172};   // e.g. 2-finger gripper fingertips
    Eigen::Vector3d pivot_point{0.45, -0.10, 0.05};
    Plane table{Eigen::Vector3d(0.004, -0.002, 1.0).normalized(), -0.008};
    Eigen::Vector2d area_min{0.25, -0.40};
    Eigen::Vector2d area_max{0.70, 0.35};
    double ceiling_z{0.45};
    double noise_m{2e-4};  // 0.2 mm sensor/operator jitter
};

class SimRobot final : public RobotInterface {
public:
    // scripted = true : each waitUntilStill() teleports to the next scripted
    //                   pose (automatic dry run, --sim --auto).
    // scripted = false: poses only change when you jog (keyboard practice).
    explicit SimRobot(bool scripted = true, SimTruth truth = {}, unsigned seed = 7);

    [[nodiscard]] std::string name() const override { return "SimRobot"; }
    Pose tcpPose() override;
    std::vector<double> jointPositions() override;
    void setTcpOffset(const Pose& tcp_in_flange) override { tcp_set_ = tcp_in_flange; }
    void enableFreedrive() override {}
    void disableFreedrive() override {}
    bool waitUntilStill(double timeout_s) override;
    void moveLinear(const Pose& target, double speed, double accel) override;
    void beginPhase(CalibPhase phase) override { phase_ = phase; index_ = 0; }

    // Practice mode: pushing the true fingertip more than `press_limit_m`
    // into the table protective-stops the arm, like the real one. The stop
    // "unlocks" by itself after `unlock_after` (standing in for the pendant).
    std::string fault() override;
    bool recover() override;
    void triggerProtectiveStop();

    double press_limit_m{0.002};
    std::chrono::milliseconds unlock_after{3000};
    [[nodiscard]] const SimTruth& truth() const { return truth_; }

private:
    void placeTcpAt(const Eigen::Vector3d& tcp_world, const Eigen::Matrix3d& R);

    bool scripted_;
    SimTruth truth_;
    std::mt19937 rng_;
    CalibPhase phase_{CalibPhase::Idle};
    int index_{0};
    Pose flange_;    // true flange pose
    Pose tcp_set_;   // TCP offset currently configured on the "controller"
    bool stopped_{false};
    std::chrono::steady_clock::time_point stopped_at_{};
};

}  // namespace sac
