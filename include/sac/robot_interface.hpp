#pragma once
// Thin abstraction over the robot. The calibration procedure only talks to
// this interface, so it runs unchanged against the real UR (ur_rtde) or
// against SimRobot for a dry run / CI.

#include "sac/pose.hpp"

#include <string>
#include <vector>

namespace sac {

enum class CalibPhase { Idle, Pivot, Table, Boundary, Ceiling, Verify };

class RobotInterface {
public:
    virtual ~RobotInterface() = default;

    [[nodiscard]] virtual std::string name() const = 0;

    // Current TCP pose in the base frame, using whatever TCP offset is active.
    virtual Pose tcpPose() = 0;

    // Current joint angles [rad], base -> wrist 3.
    virtual std::vector<double> jointPositions() = 0;

    // Set the active TCP offset (flange frame). Zero offset => tcpPose() is the flange.
    virtual void setTcpOffset(const Pose& tcp_in_flange) = 0;

    // Freedrive / teach mode so the operator can move the arm by hand.
    virtual void enableFreedrive() = 0;
    virtual void disableFreedrive() = 0;

    // Block until the arm has been held still briefly (so a recorded sample
    // isn't taken mid-motion). Returns false on timeout.
    virtual bool waitUntilStill(double timeout_s) = 0;

    // Linear move in the base frame (used only for the optional verification).
    virtual void moveLinear(const Pose& target, double speed, double accel) = 0;

    // Ask the controller whether a pose respects its safety limits.
    virtual bool isWithinSafetyLimits(const Pose& /*target*/) { return true; }

    // Empty while the arm can be commanded; otherwise a short reason, e.g.
    // "PROTECTIVE STOP" or "control script stopped".
    virtual std::string fault() { return ""; }

    // After the operator cleared the stop on the pendant: restart control
    // (re-upload the script, re-apply the TCP). True once commands work again;
    // false while the stop is still active (call again later).
    virtual bool recover() { return true; }

    // Lets the simulator know which step the operator is on. No-op on hardware.
    virtual void beginPhase(CalibPhase /*phase*/) {}
};

}  // namespace sac
