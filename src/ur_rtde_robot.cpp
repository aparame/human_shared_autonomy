#include "sac/ur_rtde_robot.hpp"

#include <ur_rtde/rtde_control_interface.h>
#include <ur_rtde/rtde_receive_interface.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace sac {

using namespace std::chrono_literals;

UrRtdeRobot::UrRtdeRobot(const std::string& ip)
    : ip_(ip),
      control_(std::make_unique<ur_rtde::RTDEControlInterface>(ip)),
      receive_(std::make_unique<ur_rtde::RTDEReceiveInterface>(ip)) {
    if (!control_->isConnected() || !receive_->isConnected()) {
        throw std::runtime_error("Could not connect to UR controller at " + ip);
    }
}

UrRtdeRobot::~UrRtdeRobot() {
    try {
        if (freedrive_) control_->endTeachMode();
        control_->stopScript();
    } catch (...) {
        // Never throw from a destructor.
    }
}

Pose UrRtdeRobot::tcpPose() { return Pose::fromUr(receive_->getActualTCPPose()); }

std::vector<double> UrRtdeRobot::jointPositions() { return receive_->getActualQ(); }

void UrRtdeRobot::setTcpOffset(const Pose& tcp_in_flange) {
    tcp_ = tcp_in_flange;
    if (!control_->setTcp(tcp_in_flange.toUr())) {
        throw std::runtime_error("setTcp() rejected by controller");
    }
    // The receive interface needs a few cycles before getActualTCPPose()
    // reflects the new offset.
    std::this_thread::sleep_for(200ms);
}

void UrRtdeRobot::enableFreedrive() {
    if (!freedrive_) {
        control_->teachMode();
        freedrive_ = true;
    }
}

void UrRtdeRobot::disableFreedrive() {
    if (freedrive_) {
        control_->endTeachMode();
        freedrive_ = false;
    }
}

bool UrRtdeRobot::waitUntilStill(double timeout_s) {
    // "Still" = linear TCP speed < 1 mm/s and angular < 0.01 rad/s for 300 ms.
    constexpr double kLin = 1e-3;
    constexpr double kAng = 1e-2;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(timeout_s);
    auto still_since = std::chrono::steady_clock::now();
    bool was_still = false;

    while (std::chrono::steady_clock::now() < deadline) {
        const auto v = receive_->getActualTCPSpeed();
        const double lin = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        const double ang = std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5]);
        const bool still = lin < kLin && ang < kAng;
        const auto now = std::chrono::steady_clock::now();
        if (still && !was_still) still_since = now;
        was_still = still;
        if (still && now - still_since > 300ms) return true;
        std::this_thread::sleep_for(10ms);
    }
    return false;
}

void UrRtdeRobot::moveLinear(const Pose& target, double speed, double accel) {
    disableFreedrive();
    if (!control_->moveL(target.toUr(), speed, accel)) {
        throw std::runtime_error("moveL failed (protective stop or unreachable pose?)");
    }
}

namespace {

std::string urFault(ur_rtde::RTDEReceiveInterface& receive, ur_rtde::RTDEControlInterface& control) {
    try {
        auto* receive_ = &receive;
        auto* control_ = &control;
        if (!receive_->isConnected()) return "lost connection to the controller";
        // Safety status bits: 2 protective stop, 4 safeguard stop, 7 emergency
        // stop, 8 violation, 9 fault.
        const std::uint32_t bits = receive_->getSafetyStatusBits();
        if (bits & (1u << 7)) return "EMERGENCY STOP";
        if (bits & (1u << 2)) return "PROTECTIVE STOP";
        if (bits & (1u << 4)) return "SAFEGUARD STOP";
        if (bits & ((1u << 8) | (1u << 9))) return "safety FAULT / violation";
        const int mode = receive_->getRobotMode();
        if (mode != 7) {
            static const char* names[] = {"disconnected", "confirm safety", "booting", "power off",
                                          "power on", "idle (brakes on)", "backdrive"};
            const std::string n = (mode >= 0 && mode <= 6) ? names[mode] : std::to_string(mode);
            return "robot not running (" + n + ")";
        }
        if (!control_->isConnected()) return "control connection closed";
        if (!control_->isProgramRunning()) return "control script stopped";
    } catch (const std::exception& e) {
        return std::string("status read failed: ") + e.what();
    }
    return "";
}

}  // namespace

std::string UrRtdeRobot::fault() { return urFault(*receive_, *control_); }

// ---------------------------------------------------------------------------
UrServoRobot::UrServoRobot(const std::string& ip)
    : ip_(ip),
      control_(std::make_unique<ur_rtde::RTDEControlInterface>(ip)),
      receive_(std::make_unique<ur_rtde::RTDEReceiveInterface>(ip)) {
    if (!control_->isConnected() || !receive_->isConnected()) {
        throw std::runtime_error("Could not connect to UR controller at " + ip);
    }
}

UrServoRobot::~UrServoRobot() {
    try {
        control_->servoStop();
        control_->stopScript();
    } catch (...) {
    }
}

Joints UrServoRobot::q() { return toJoints(receive_->getActualQ()); }

std::optional<Pose> UrServoRobot::controllerTcp() { return Pose::fromUr(receive_->getActualTCPPose()); }

void UrServoRobot::setTcp(const Pose& tcp_in_flange) {
    if (!control_->setTcp(tcp_in_flange.toUr())) throw std::runtime_error("setTcp() rejected by controller");
    std::this_thread::sleep_for(200ms);
}

void UrServoRobot::servo(const Joints& q, double dt, double lookahead, double gain) {
    // Our own period clock: ur_rtde's waitPeriod() uses the RTDE frequency
    // (125 Hz CB3 / 500 Hz e-Series), not the rate we stream at.
    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt));
    const auto now = Clock::now();
    if (next_.time_since_epoch().count() == 0 || now > next_ + 5 * period) next_ = now;  // (re)start
    if (!control_->servoJ(toVector(q), 0.0, 0.0, dt, lookahead, gain)) throw std::runtime_error("servoJ rejected");
    next_ += period;
    std::this_thread::sleep_until(next_ - 300us);  // sleep most of it, spin the rest
    while (Clock::now() < next_) {
    }
}

void UrServoRobot::servoStop() {
    control_->servoStop(2.0);
    next_ = {};
}

std::string UrServoRobot::fault() { return urFault(*receive_, *control_); }

bool UrServoRobot::pressDown(const PressAction& a, const std::atomic<bool>& stop, PressResult& out) {
    using Clock = std::chrono::steady_clock;
    control_->servoStop(2.0);
    std::this_thread::sleep_for(100ms);
    try {
        control_->zeroFtSensor();  // remove the held block's weight from the force estimate
    } catch (...) {
    }
    // Compliant along base z only: push down with `force`, at most `speed`.
    // x, y and rotations stay position-controlled (limits = allowed deviation).
    //
    // A stall (no z motion for 250 ms) only counts as seated once A has come
    // down (nearly) the full stud height. A stall short of that means the
    // studs are resisting: raise the force a step and keep pushing, up to
    // max_force. The whole press is traced for press_trace.csv.
    const std::vector<double> frame(6, 0.0);
    const std::vector<int> sel{0, 0, 1, 0, 0, 0};
    const std::vector<double> limits{0.002, 0.002, a.speed, 0.02, 0.02, 0.02};
    const double max_force = std::max(a.force, a.max_force);
    const double seated_at = a.seat_travel > 0 ? a.seat_travel - a.seat_tolerance : 0.0;
    double force = a.force;
    out = PressResult{};
    out.trace.reserve(1000);
    const double z0 = receive_->getActualTCPPose()[2];
    const auto start = Clock::now();
    auto phase_start = start;  // since the last force change
    auto still_since = start;
    bool was_still = false;
    auto next = start;
    auto finish = [&] { control_->forceModeStop(); };
    for (;;) {
        const std::vector<double> wrench{0, 0, -force, 0, 0, 0};
        if (!control_->forceMode(frame, sel, wrench, 2, limits)) {
            finish();
            throw std::runtime_error("forceMode rejected");
        }
        next += 8ms;
        std::this_thread::sleep_until(next);
        if (stop) {
            finish();
            throw std::runtime_error("stopped by operator");
        }
        if (const auto f = fault(); !f.empty()) {
            finish();
            throw std::runtime_error("robot stopped: " + f);
        }
        const double travel = z0 - receive_->getActualTCPPose()[2];
        const double vz = receive_->getActualTCPSpeed()[2];
        const double fz = receive_->getActualTCPForce()[2];
        const auto now = Clock::now();
        const double t = std::chrono::duration<double>(now - start).count();
        out.trace.push_back({t, travel, vz, fz, force});
        out.travel = travel;
        out.final_force = force;
        out.peak_fz = std::max(out.peak_fz, std::abs(fz));
        if (travel >= a.max_travel) {
            out.reason = "max travel";
            break;
        }
        if (t > a.timeout_s) {
            out.reason = "timeout";
            break;
        }
        const bool still = std::abs(vz) < 0.001;
        if (still && !was_still) still_since = now;
        was_still = still;
        if (now - phase_start > 300ms && still && now - still_since > 250ms) {
            if (travel >= seated_at) {
                out.reason = "seated";
                break;
            }
            if (force >= max_force || a.force_step <= 0) {
                out.reason = "stalled at max force";
                break;
            }
            force = std::min(force + a.force_step, max_force);  // stuck on the studs: push harder
            phase_start = now;
            was_still = false;
        }
    }
    finish();
    std::this_thread::sleep_for(100ms);
    out.travel = z0 - receive_->getActualTCPPose()[2];
    return true;
}

bool UrRtdeRobot::recover() {
    try {
        if (!receive_->isConnected() && !receive_->reconnect()) return false;
        const std::string f = fault();
        if (f.empty()) return true;
        // Only the software side can be fixed from here; stops, brakes and
        // power are the operator's job on the pendant.
        if (f != "control script stopped" && f != "control connection closed") return false;
        if (!control_->isConnected()) {
            if (!control_->reconnect()) return false;
        } else if (!control_->reuploadScript()) {
            return false;
        }
        for (int i = 0; i < 40 && !control_->isProgramRunning(); ++i) std::this_thread::sleep_for(50ms);
        if (!control_->isProgramRunning()) return false;
        const bool was_freedrive = freedrive_;
        freedrive_ = false;
        setTcpOffset(tcp_);
        if (was_freedrive) enableFreedrive();
        return fault().empty();
    } catch (const std::exception&) {
        return false;
    }
}

bool UrRtdeRobot::isWithinSafetyLimits(const Pose& target) {
    return control_->isPoseWithinSafetyLimits(target.toUr());
}

}  // namespace sac
