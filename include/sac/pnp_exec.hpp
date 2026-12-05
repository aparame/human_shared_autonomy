#pragma once
// Running a pick-and-place Plan: a fixed-rate servo loop for the arm and a
// blocking grasp interface for the gripper.
//
// The loop streams the precomputed joint samples with servoJ, one per control
// period, and every period checks: controller faults (protective stop etc.),
// tracking error, loop timing, and the stop flag (Ctrl-C). At the end of each
// motion it holds the final sample until the arm has settled, so the gripper
// only ever acts on a still arm.

#include "sac/gripper.hpp"
#include "sac/pick_place.hpp"
#include "sac/ur_kinematics.hpp"

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace sac {

// ---------------------------------------------------------------------------
// Arm
// ---------------------------------------------------------------------------
// What happened during a force-mode press (for the report and press_trace.csv).
struct PressResult {
    struct Sample {
        double t, travel, vz, fz, force_cmd;  // s, m, m/s, N (controller TCP force, base z), N
    };
    std::string reason;       // "seated", "max travel", "stalled at max force", "timeout"
    double travel{0.0};       // m, total descent
    double final_force{0.0};  // N, last commanded
    double peak_fz{0.0};      // N, largest |measured TCP force z|
    std::vector<Sample> trace;
};

class ServoRobot {
public:
    virtual ~ServoRobot() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    virtual Joints q() = 0;
    // Controller's own TCP pose, if it can report one (model check).
    virtual std::optional<Pose> controllerTcp() { return std::nullopt; }
    virtual void setTcp(const Pose& /*tcp_in_flange*/) {}
    // One control period: command `q`, then wait for the period to end.
    virtual void servo(const Joints& q, double dt, double lookahead, double gain) = 0;
    virtual void servoStop() = 0;
    // Empty when OK, else e.g. "PROTECTIVE STOP".
    virtual std::string fault() { return ""; }
    // Force-controlled push straight down (base -z). Returns false if this
    // backend has no force mode (the executor then uses the position path).
    virtual bool pressDown(const PressAction& /*a*/, const std::atomic<bool>& /*stop*/, PressResult& /*out*/) {
        return false;
    }
};

// Ideal arm with a first-order lag (time constant tau), for dry runs / tests.
class SimServoRobot final : public ServoRobot {
public:
    SimServoRobot(const Joints& q0, double tau = 0.02, bool realtime = false) : q_(q0), tau_(tau), realtime_(realtime) {}
    [[nodiscard]] std::string name() const override { return realtime_ ? "simulated UR5 (real time)" : "simulated UR5"; }
    Joints q() override { return q_; }
    void servo(const Joints& q, double dt, double lookahead, double gain) override;
    void servoStop() override {}

private:
    Joints q_;
    double tau_;
    bool realtime_;
    std::chrono::steady_clock::time_point next_{};
};

// ---------------------------------------------------------------------------
// Gripper
// ---------------------------------------------------------------------------
struct GripResult {
    bool object{false};    // stopped on an object while closing
    double width{0.0};     // measured opening [m]
};

class GraspGripper {
public:
    virtual ~GraspGripper() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    // Blocks until the fingers stop (or timeout -> throws).
    virtual GripResult moveTo(double width, double timeout_s) = 0;
};

// Simulated: the fingers move at the Robotiq speed for `spec.speed` (in real
// time if asked); closing past `object_width` (when set) stops on the object.
class SimGraspGripper final : public GraspGripper {
public:
    explicit SimGraspGripper(GripperSpec spec = {}, bool realtime = false) : spec_(spec), realtime_(realtime) {}
    [[nodiscard]] std::string name() const override { return "simulated gripper"; }
    GripResult moveTo(double width, double timeout_s) override;
    double object_width{0.0};  // set by the executor from the plan (what would be between the fingers)
    [[nodiscard]] double width() const { return width_; }

private:
    GripperSpec spec_;
    bool realtime_;
    double width_{0.0};
};

class RobotiqGraspGripper final : public GraspGripper {
public:
    RobotiqGraspGripper(RobotiqSerialConfig cfg, const GripperSpec& spec);
    [[nodiscard]] std::string name() const override { return g_.name(); }
    GripResult moveTo(double width, double timeout_s) override;

private:
    RobotiqSerialGripper g_;
    GripperSpec spec_;
};

// ---------------------------------------------------------------------------
// Executor
// ---------------------------------------------------------------------------
struct StepReport {
    std::string label;
    double duration{0.0};
    double mean_rate_hz{0.0};
    double worst_period_ms{0.0};
    double max_tracking_rad{0.0};
    double settle_s{0.0};
    double seat_error{0.0};  // Press: final height - seated height [m]
    std::optional<PressResult> press;  // Press in force mode
    GripResult grip;
};

struct ExecCallbacks {
    std::function<void(std::size_t index, const PlanStep&)> step_started;
    std::function<void(std::size_t index, const StepReport&)> step_done;
    // Called after every force-mode press, also when it then fails the seat check.
    std::function<void(std::size_t index, const PressResult&)> press_done;
};

// Runs the plan. Throws on any failure (fault, tracking error, missed grasp,
// stop request), after commanding servoStop. `stop` is polled every period.
std::vector<StepReport> executePlan(const Plan& plan, const TaskConfig& cfg, ServoRobot& robot, GraspGripper& gripper,
                                    const std::atomic<bool>& stop, const ExecCallbacks& cb = {});

// Tries SCHED_FIFO for the calling thread; returns a note if it was not possible.
std::string tryRealtimePriority(int priority = 80);

}  // namespace sac
