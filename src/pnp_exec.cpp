#include "sac/pnp_exec.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace sac {

using Clock = std::chrono::steady_clock;

// ---------------------------------------------------------------------------
// Simulation
// ---------------------------------------------------------------------------
void SimServoRobot::servo(const Joints& q, double dt, double /*lookahead*/, double /*gain*/) {
    const double alpha = 1.0 - std::exp(-dt / tau_);
    for (int i = 0; i < 6; ++i) q_[i] += alpha * (q[i] - q_[i]);
    if (realtime_) {
        const auto now = Clock::now();
        if (next_.time_since_epoch().count() == 0 || now > next_ + std::chrono::milliseconds(50)) next_ = now;
        next_ += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt));
        std::this_thread::sleep_until(next_);
    }
}

GripResult SimGraspGripper::moveTo(double width, double /*timeout_s*/) {
    const bool caught = object_width > 0.0 && width < object_width;
    const double stop_at = caught ? object_width : width;
    const double secs = gripperSeconds(spec_, width_, stop_at);
    if (realtime_) std::this_thread::sleep_for(std::chrono::duration<double>(secs));
    width_ = stop_at;
    return {caught, stop_at};
}

// ---------------------------------------------------------------------------
// Robotiq
// ---------------------------------------------------------------------------
RobotiqGraspGripper::RobotiqGraspGripper(RobotiqSerialConfig cfg, const GripperSpec& spec)
    : g_(std::move(cfg)), spec_(spec) {
    // Wait for activation to complete (gSTA == 3); first activation takes ~1-2 s.
    const auto deadline = Clock::now() + std::chrono::seconds(6);
    while (g_.status().activation != 3) {
        if (Clock::now() > deadline) throw std::runtime_error("Robotiq gripper did not finish activating");
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

GripResult RobotiqGraspGripper::moveTo(double width, double timeout_s) {
    using namespace std::chrono_literals;
    auto toCounts = [&](double w) {
        const double c = (1.0 - std::clamp(w, 0.0, spec_.stroke) / spec_.stroke) * spec_.counts_full_close;
        return static_cast<std::uint8_t>(std::clamp(std::lround(c), 0L, 255L));
    };
    auto toWidth = [&](int counts) { return std::max(0.0, spec_.stroke * (1.0 - counts / spec_.counts_full_close)); };

    // "Fully closed" (width <= 0) sends 255, the gripper's real end of travel,
    // not the linear map's 0 mm count: where the pads actually meet depends on
    // the gripper and its pads, and a grasp must never stop short of a block.
    const std::uint8_t target = width <= 0.0 ? 255 : toCounts(width);
    const int start_pos = g_.status().position;
    g_.command(target, static_cast<std::uint8_t>(spec_.speed), static_cast<std::uint8_t>(spec_.force));
    const auto t0 = Clock::now();
    const auto deadline = t0 + std::chrono::duration<double>(timeout_s);
    // Right after a new request the status can still show the PREVIOUS move's
    // result (e.g. gOBJ = 3 "reached" from the last open) for a few cycles.
    // Only trust gOBJ once this move has visibly started: gOBJ went to 0
    // (moving) or the fingers moved. If they had nothing to do (already at
    // the target), accept after a short wait.
    bool started = std::abs(start_pos - static_cast<int>(target)) <= 1;
    auto stable_since = t0;
    int last_pos = start_pos;
    for (;;) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        const RobotiqStatus s = g_.status();
        const auto now = Clock::now();
        if (s.fault != 0 && s.fault != 5) {  // 5 = "action delayed, activation must complete" (transient)
            throw std::runtime_error("Robotiq fault code " + std::to_string(s.fault));
        }
        if (s.object == 0 || std::abs(s.position - start_pos) > 2) started = true;
        if (s.position != last_pos) {
            last_pos = s.position;
            stable_since = now;
        }
        // gOBJ: 0 = moving; 1 = stopped on contact opening; 2 = stopped on contact closing; 3 = reached the target.
        if (started && s.position_request == target && s.object != 0) return {s.object == 2, toWidth(s.position)};
        // Fallback: never saw it move, but it has sat still for 0.5 s with the request acknowledged.
        if (!started && s.position_request == target && s.object != 0 && now - stable_since > 500ms &&
            now - t0 > 500ms) {
            return {s.object == 2, toWidth(s.position)};
        }
        if (now > deadline) throw std::runtime_error("gripper did not stop within the timeout");
    }
}

// ---------------------------------------------------------------------------
// Executor
// ---------------------------------------------------------------------------
namespace {

struct StopRequested : std::runtime_error {
    StopRequested() : std::runtime_error("stopped by operator") {}
};

// Smooth joint-space blend from the actual configuration to `target`
// (septic, synchronized), so a small mismatch never becomes a step command.
void blendTo(const Joints& target, const TaskConfig& cfg, ServoRobot& robot, const std::atomic<bool>& stop) {
    const Joints from = robot.q();
    const double d = maxAbsDiff(from, target);
    if (d < 1e-4) return;
    const auto& J = cfg.motion.joint;
    const double T = std::max(0.25, profileDuration(Profile::Septic, d, 0.3 * J.v, 0.3 * J.a, 0.3 * J.j));
    const double dt = 1.0 / cfg.motion.rate_hz;
    for (double t = dt; t < T + dt; t += dt) {
        const double s = profile(Profile::Septic, std::min(t / T, 1.0), 0);
        Joints q;
        for (int i = 0; i < 6; ++i) q[i] = from[i] + s * (target[i] - from[i]);
        robot.servo(q, dt, cfg.exec.servo_lookahead, cfg.exec.servo_gain);
        if (stop) throw StopRequested();
        const std::string f = robot.fault();
        if (!f.empty()) throw std::runtime_error("robot stopped: " + f);
    }
}

StepReport runMove(const PlanStep& step, const TaskConfig& cfg, ServoRobot& robot, const std::atomic<bool>& stop) {
    const auto& tr = step.traj;
    const auto& ex = cfg.exec;
    StepReport rep;
    rep.label = step.label;

    const Joints here = robot.q();
    if (maxAbsDiff(here, tr.q.front()) > 0.03) {
        throw std::runtime_error("arm is " + std::to_string(maxAbsDiff(here, tr.q.front())) +
                                 " rad away from where \"" + step.label + "\" starts");
    }
    blendTo(tr.q.front(), cfg, robot, stop);
    auto checkSafety = [&](const Joints& cmd) {
        if (stop) throw StopRequested();
        const std::string f = robot.fault();
        if (!f.empty()) throw std::runtime_error("robot stopped: " + f);
        const double err = maxAbsDiff(robot.q(), cmd);
        rep.max_tracking_rad = std::max(rep.max_tracking_rad, err);
        if (err > ex.max_tracking_error) {
            throw std::runtime_error("tracking error " + std::to_string(err) + " rad exceeds the limit");
        }
    };

    const auto t_start = Clock::now();
    auto t_prev = t_start;
    double worst = 0.0;
    for (const Joints& q : tr.q) {
        robot.servo(q, tr.dt, ex.servo_lookahead, ex.servo_gain);
        const auto now = Clock::now();
        worst = std::max(worst, std::chrono::duration<double>(now - t_prev).count());
        t_prev = now;
        checkSafety(q);
    }
    const auto t_end = Clock::now();
    rep.duration = std::chrono::duration<double>(t_end - t_start).count();
    rep.mean_rate_hz = static_cast<double>(tr.q.size()) / std::max(rep.duration, 1e-9);
    rep.worst_period_ms = worst * 1e3;

    // Hold the last sample until the arm is still on it.
    const Joints& goal = tr.q.back();
    const auto settle_deadline = t_end + std::chrono::duration<double>(ex.settle_timeout_s);
    while (maxAbsDiff(robot.q(), goal) > ex.settle_tolerance) {
        if (Clock::now() > settle_deadline) {
            robot.servoStop();
            throw std::runtime_error("arm did not settle at the end of \"" + step.label + "\"");
        }
        robot.servo(goal, tr.dt, ex.servo_lookahead, ex.servo_gain);
        if (stop) throw StopRequested();
        const std::string f = robot.fault();
        if (!f.empty()) throw std::runtime_error("robot stopped: " + f);
    }
    robot.servoStop();
    rep.settle_s = std::chrono::duration<double>(Clock::now() - t_end).count();
    return rep;
}

}  // namespace

std::vector<StepReport> executePlan(const Plan& plan, const TaskConfig& cfg, ServoRobot& robot, GraspGripper& gripper,
                                    const std::atomic<bool>& stop, const ExecCallbacks& cb) {
    std::vector<StepReport> out;
    auto* sim_gripper = dynamic_cast<SimGraspGripper*>(&gripper);
    try {
        for (std::size_t i = 0; i < plan.steps.size(); ++i) {
            const auto& step = plan.steps[i];
            if (stop) throw StopRequested();
            if (cb.step_started) cb.step_started(i, step);
            StepReport rep;
            if (step.kind == PlanStep::Kind::Move) {
                rep = runMove(step, cfg, robot, stop);
            } else if (step.kind == PlanStep::Kind::Press) {
                const auto t0 = Clock::now();
                PressResult pr;
                const bool forced = cfg.insert.mode == "force" &&
                                    (blendTo(step.traj.q.front(), cfg, robot, stop), robot.pressDown(step.press, stop, pr));
                if (forced) {
                    rep.label = step.label;
                    rep.duration = std::chrono::duration<double>(Clock::now() - t0).count();
                    rep.press = pr;
                    if (cb.press_done) cb.press_done(i, pr);
                } else {
                    rep = runMove(step, cfg, robot, stop);  // position mode / simulation
                }
                // Seated? Compare the fingertip height with the planned seated height.
                const UrKinematics kin;
                const double z = (kin.flange(robot.q()) * plan.tcp).position.z();
                const double want = step.traj.tcp.back().position.z();
                rep.seat_error = z - want;
                if (std::abs(z - want) > step.press.seat_tolerance) {
                    char buf[320];
                    std::snprintf(buf, sizeof buf, "\"%s\": block A ended %.1f mm %s the seated height (limit %.1f mm)",
                                  step.label.c_str(), std::abs(z - want) * 1e3, z > want ? "ABOVE" : "BELOW",
                                  step.press.seat_tolerance * 1e3);
                    std::string msg = buf;
                    if (forced) {
                        std::snprintf(buf, sizeof buf,
                                      "; force mode stopped on \"%s\" after %.1f of %.1f mm descent, at %.0f N "
                                      "commanded, peak measured %.0f N",
                                      pr.reason.c_str(), pr.travel * 1e3, step.press.seat_travel * 1e3,
                                      pr.final_force, pr.peak_fz);
                        msg += buf;
                    }
                    throw std::runtime_error(msg);
                }
            } else {
                rep.label = step.label;
                if (sim_gripper) sim_gripper->object_width = step.grip.expect_object ? step.grip.object_width : 0.0;
                const auto t0 = Clock::now();
                rep.grip = gripper.moveTo(step.grip.width, cfg.gripper.timeout_s);
                rep.duration = std::chrono::duration<double>(Clock::now() - t0).count();
                if (step.grip.expect_object && cfg.gripper.check_grasp) {
                    if (!rep.grip.object) {
                        throw std::runtime_error("\"" + step.label + "\": the gripper closed without catching anything (stopped at " +
                                                 std::to_string(rep.grip.width * 1e3) + " mm)");
                    }
                    if (std::abs(rep.grip.width - step.grip.object_width) > cfg.gripper.width_tolerance) {
                        throw std::runtime_error("\"" + step.label + "\": caught something " +
                                                 std::to_string(rep.grip.width * 1e3) + " mm wide, expected " +
                                                 std::to_string(step.grip.object_width * 1e3) + " mm");
                    }
                }
            }
            out.push_back(rep);
            if (cb.step_done) cb.step_done(i, rep);
        }
    } catch (...) {
        try {
            robot.servoStop();
        } catch (...) {
        }
        throw;
    }
    return out;
}

std::string tryRealtimePriority(int priority) {
    sched_param sp{};
    sp.sched_priority = priority;
    if (const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp); rc != 0) {
        return "no real-time priority (" + std::string(std::strerror(rc)) +
               "); timing may jitter under load. Grant it with: sudo setcap cap_sys_nice+ep <binary>, "
               "or an rtprio entry in /etc/security/limits.conf";
    }
    mlockall(MCL_CURRENT | MCL_FUTURE);
    return "";
}

}  // namespace sac
