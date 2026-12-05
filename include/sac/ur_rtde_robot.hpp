#pragma once
// RobotInterface backed by SDU's ur_rtde library (RTDE protocol, UR CB3 / e-Series).

#include "sac/pnp_exec.hpp"
#include "sac/robot_interface.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace ur_rtde {
class RTDEControlInterface;
class RTDEReceiveInterface;
}  // namespace ur_rtde

namespace sac {

class UrRtdeRobot final : public RobotInterface {
public:
    explicit UrRtdeRobot(const std::string& ip);
    ~UrRtdeRobot() override;

    UrRtdeRobot(const UrRtdeRobot&) = delete;
    UrRtdeRobot& operator=(const UrRtdeRobot&) = delete;

    [[nodiscard]] std::string name() const override { return "UR @ " + ip_; }
    Pose tcpPose() override;
    std::vector<double> jointPositions() override;
    void setTcpOffset(const Pose& tcp_in_flange) override;
    void enableFreedrive() override;
    void disableFreedrive() override;
    bool waitUntilStill(double timeout_s) override;
    void moveLinear(const Pose& target, double speed, double accel) override;
    bool isWithinSafetyLimits(const Pose& target) override;
    std::string fault() override;
    bool recover() override;

private:
    std::string ip_;
    std::unique_ptr<ur_rtde::RTDEControlInterface> control_;
    std::unique_ptr<ur_rtde::RTDEReceiveInterface> receive_;
    bool freedrive_{false};
    Pose tcp_;  // re-applied after a recovery
};

// Servo-streaming UR backend for the pick-and-place executor.
class UrServoRobot final : public ServoRobot {
public:
    explicit UrServoRobot(const std::string& ip);
    ~UrServoRobot() override;
    UrServoRobot(const UrServoRobot&) = delete;
    UrServoRobot& operator=(const UrServoRobot&) = delete;

    [[nodiscard]] std::string name() const override { return "UR @ " + ip_; }
    Joints q() override;
    std::optional<Pose> controllerTcp() override;
    void setTcp(const Pose& tcp_in_flange) override;
    void servo(const Joints& q, double dt, double lookahead, double gain) override;
    void servoStop() override;
    std::string fault() override;
    bool pressDown(const PressAction& a, const std::atomic<bool>& stop, PressResult& out) override;

private:
    std::string ip_;
    std::unique_ptr<ur_rtde::RTDEControlInterface> control_;
    std::unique_ptr<ur_rtde::RTDEReceiveInterface> receive_;
    std::chrono::steady_clock::time_point next_{};
};

}  // namespace sac
