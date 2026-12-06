// Tests for the model-based pick-and-place controller (no hardware needed).
// Run from the repository root (uses calibration.json + config/ when present).
#include "sac/calibration_io.hpp"
#include "sac/pick_place.hpp"
#include "sac/pnp_exec.hpp"

#include <atomic>
#include <chrono>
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

using namespace sac;

void testKinematics() {
    UrKinematics k;
    std::mt19937 g(3);
    std::uniform_real_distribution<double> u(-M_PI, M_PI);
    int ok = 0;
    for (int i = 0; i < 1000; ++i) {
        Joints q;
        for (auto& v : q) v = u(g);
        const auto s = k.inverse(k.flange(q), q);
        if (s && maxAbsDiff(*s, q) < 1e-6) ++ok;
    }
    check(ok == 1000, "IK recovers the configuration for 1000 random poses");
}

void testCalibrationAgreement(const CalibrationData& cal) {
    UrKinematics k;
    Pose tcp;
    tcp.position = cal.tcp_offset;
    std::vector<Eigen::Vector3d> pts = cal.table_points;
    pts.insert(pts.end(), cal.boundary_points.begin(), cal.boundary_points.end());
    double worst = 0.0;
    for (std::size_t i = 0; i < pts.size() && i < cal.recorded_joints.size(); ++i) {
        worst = std::max(worst, ((k.flange(toJoints(cal.recorded_joints[i])) * tcp).position - pts[i]).norm());
    }
    std::printf("       nominal UR5 model vs controller on calibration points: worst %.2f mm\n", worst * 1e3);
    check(worst < 0.003, "nominal UR5 model matches the controller within 3 mm");
}

void testProfiles() {
    for (Profile p : {Profile::Quintic, Profile::Septic}) {
        bool ends = std::abs(profile(p, 0, 0)) < 1e-12 && std::abs(profile(p, 1, 0) - 1) < 1e-12;
        for (int d = 1; d <= 2; ++d) ends = ends && std::abs(profile(p, 1e-9, d)) < 1e-6 && std::abs(profile(p, 1 - 1e-9, d)) < 1e-6;
        check(ends, p == Profile::Septic ? "septic: rest-to-rest (pos, vel, acc)" : "quintic: rest-to-rest (pos, vel, acc)");
    }
    check(std::abs(profile(Profile::Septic, 1e-9, 3)) < 1e-5 && std::abs(profile(Profile::Septic, 1 - 1e-9, 3)) < 1e-5,
          "septic: zero jerk at both ends");
    check(std::abs(profilePeaks(Profile::Quintic).v - 1.875) < 1e-3 && std::abs(profilePeaks(Profile::Septic).v - 2.1875) < 1e-3,
          "profile peak velocities (1.875, 2.1875)");
    const double T = profileDuration(Profile::Septic, 0.3, 0.25, 1.0, 8.0);
    const auto k = profilePeaks(Profile::Septic);
    check(0.3 * k.v / T <= 0.25 + 1e-9 && 0.3 * k.a / (T * T) <= 1.0 + 1e-9 && 0.3 * k.j / (T * T * T) <= 8.0 + 1e-9,
          "profile duration respects v / a / j limits");
    check(std::abs(profile(Profile::Septic, profileInverse(Profile::Septic, 0.37), 0) - 0.37) < 1e-9, "profile inverse");
}

void testMotionGeometry() {
    Pose a, b;
    a.position = {-0.45, -0.30, -0.36};
    a.rotation = toolDown(0.0);
    b.position = {-0.45, 0.25, -0.34};
    b.rotation = toolDown(0.6);
    const double zc0 = -0.27, zc1 = -0.25;
    CartesianLimits lim;
    CartesianMotion m(a, b, zc0, zc1, -0.22, lim);
    const double T = m.duration(), dt = 0.001;
    bool sideways_only_when_clear = true, vertical_ends = true;
    double worst_da = 0.0, worst_v = 0.0, worst_a = 0.0, worst_j = 0.0;
    auto prev = m.at(0);
    for (double t = dt; t <= T + 1e-12; t += dt) {
        const auto s = m.at(t);
        const double vxy = s.vel.head<2>().norm();
        if (vxy > 1e-9 && s.pose.position.z() < std::min(zc0, zc1) - 1e-9) sideways_only_when_clear = false;
        const double z = s.pose.position.z();
        if ((z < zc0 && t < 0.5 * T && vxy > 1e-9) || (z < zc1 && t > 0.5 * T && vxy > 1e-9)) vertical_ends = false;
        worst_da = std::max(worst_da, (s.acc - prev.acc).norm());
        worst_v = std::max(worst_v, s.vel.norm());
        worst_a = std::max(worst_a, s.acc.norm());
        worst_j = std::max(worst_j, s.jerk.norm());
        prev = s;
    }
    check(sideways_only_when_clear && vertical_ends, "sideways motion only above the clearance heights; vertical ends");
    // Continuous acceleration: no step larger than (sqrt(2) x jerk limit) x dt.
    check(worst_da <= std::sqrt(2.0) * lim.linear.j * dt * 1.05, "acceleration is continuous (bounded jerk)");
    const auto end = m.at(T);
    check((end.pose.position - b.position).norm() < 1e-12 && (end.pose.rotation - b.rotation).norm() < 1e-9 &&
              end.vel.norm() < 1e-12 && end.acc.norm() < 1e-12,
          "lands exactly on the target, at rest");
    std::printf("       motion %.2f s, peak v %.3f m/s, a %.3f m/s^2, j %.2f m/s^3\n", T, worst_v, worst_a, worst_j);
    check(m.xyStart() > 0.0 && m.xyEnd() < T, "xy travel overlaps the rise and fall (rounded corners)");
}

void testFingerModel(const TaskConfig& cfg) {
    const auto& g = cfg.gripper;
    bool mono = true;
    double prev = -1;
    for (double w = 0; w <= g.stroke + 1e-12; w += g.stroke / 50) {
        const double r = fingertipRise(g, w);
        mono = mono && r > prev;
        prev = r;
    }
    check(std::abs(fingertipRise(g, 0)) < 1e-12 && std::abs(fingertipRise(g, g.stroke) - g.finger_rise_open) < 1e-9 && mono,
          "finger arc: closed = TCP, fully open = finger_rise_open, higher the wider it opens");
    const double v = g.speed_min_mps + (g.speed_max_mps - g.speed_min_mps) * g.speed / 255.0;
    check(std::abs(gripperSeconds(g, 0.0545, 0.0305) - 0.024 / v) < 1e-9, "gripper timing from the Robotiq speed setting");
}

void testPlan(const CalibrationData& cal, const TaskConfig& cfg) {
    Scene sc;
    sc.block_a = {{-0.45, -0.30}, 0.0};
    sc.block_b = {{-0.45, -0.05}, 15.0 * M_PI / 180};
    sc.box = {{-0.43, 0.25}, 0.0};
    UrKinematics k;
    // Start above the middle of the workspace, seeded from a calibration pose.
    Pose tcp;
    tcp.position = cal.tcp_offset;
    const Joints seed = toJoints(cal.recorded_joints.front());
    Pose start;
    start.position = {-0.43, -0.10, cal.workspace.min.z() + 0.25};
    start.rotation = toolDown(toolYaw((k.flange(seed) * tcp).rotation));
    const Joints q0 = *k.inverse(start * tcp.inverse(), seed);

    Plan plan;
    bool ok = true;
    try {
        plan = planPickPlace(cfg, cal, sc, q0, k);
    } catch (const std::exception& e) {
        std::printf("       %s\n", e.what());
        ok = false;
    }
    check(ok && plan.steps.size() == 11, "full task plans on the real calibration (11 steps, with press-fit)");
    if (!ok) return;

    const double h = cfg.block.size_z, stud = cfg.block.stud_height;
    auto endOf = [&](std::size_t i) { return plan.steps[i].traj.tcp.back().position; };
    const double tA = cal.table.heightAt(-0.45, -0.30), tB = cal.table.heightAt(-0.45, -0.05),
                 tX = cal.table.heightAt(-0.43, 0.25);
    const double riseB = fingertipRise(cfg.gripper, cfg.block.size_x);
    check(std::abs(endOf(1).z() + riseB - (tA + singleTipAboveBottom(cfg))) < 1e-9,
          "grasps A with the closed-on-block fingertips at the planned height");
    // Every gripper action: fingertips start/end where the arc model says, never too near the table.
    bool tips = true, descend = true;
    for (const auto& st : plan.steps) {
        if (st.kind != PlanStep::Kind::Grip) continue;
        const auto& gr = st.grip;
        tips = tips && std::min(gr.tip_z_before, gr.tip_z_after) - gr.table_z >= cfg.gripper.min_tip_clearance - 1e-9 &&
               std::abs(gr.tip_z_after - (gr.tcp.position.z() + fingertipRise(cfg.gripper, gr.final_width))) < 1e-12;
        if (gr.expect_object) descend = descend && gr.tip_z_after < gr.tip_z_before;
    }
    check(tips, "fingertips stay above the minimum table clearance in every open / close");
    check(descend, "closing on a block lowers the fingertips (simulated finger arc)");
    check(std::abs(plan.steps[2].grip.tip_z_after - tA - singleTipAboveBottom(cfg)) < 1e-9,
          "after closing on A the fingertips are exactly at the planned grip height");
    const double tip1 = singleTipAboveBottom(cfg) - riseB;  // TCP above the held block's bottom
    check(std::abs(endOf(3).z() - (tB + h + stud + cfg.insert.approach_gap + tip1)) < 1e-9 &&
              (endOf(3).head<2>() - sc.block_b.xy).norm() < 1e-9,
          "carries A to just above B's studs");
    const auto& press = plan.steps[4];
    check(press.kind == PlanStep::Kind::Press && std::abs(endOf(4).z() - (tB + h + tip1)) < 1e-9 &&
              (endOf(4) - endOf(3)).head<2>().norm() < 1e-12 &&
              std::abs(press.press.max_travel - (stud + cfg.insert.approach_gap + cfg.insert.overtravel)) < 1e-12 &&
              press.stats.peak_lin_v <= cfg.insert.speed * 1.02,
          "presses A straight down onto B until seated, slowly, with bounded travel");
    check(std::abs(endOf(6).z() - (tB + stackTipAboveBottom(cfg) - riseB)) < 1e-9 && (endOf(6) - endOf(4)).head<2>().norm() < 1e-12,
          "lowers straight down around the stack");
    check(std::abs(endOf(8).z() - (tX + cfg.box.floor_thickness + cfg.motion.drop_gap + stackTipAboveBottom(cfg) - riseB)) < 1e-9,
          "puts the stack on the box floor");
    // A placed on B must be aligned with B (yaw mod 90 deg for a square block).
    const double place_yaw = toolYaw(plan.steps[4].traj.tcp.back().rotation) - cfg.gripper.closing_yaw;
    const double period = std::abs(cfg.block.size_x - cfg.block.size_y) < 1e-3 ? M_PI / 2 : M_PI;
    const double rel = std::fmod(std::abs(place_yaw - sc.block_b.yaw) + 1e-9, period);
    check(rel < 1e-6 || std::abs(rel - period) < 1e-6, "A is aligned with B when placed");

    bool limits = true, rest = true, rate = true;
    for (const auto& s : plan.steps) {
        if (s.kind != PlanStep::Kind::Move) continue;
        const auto& st = s.stats;
        const auto& L = cfg.motion.cart.linear;
        limits = limits && st.peak_lin_v <= L.v * 1.02 && st.peak_lin_a <= L.a * 1.02 &&
                 st.peak_joint_v <= cfg.motion.joint.v * 1.02 && st.peak_joint_a <= cfg.motion.joint.a * 1.03;
        rest = rest && s.traj.tcp_vel.front().norm() < 1e-9 && s.traj.tcp_vel.back().norm() < 1e-9;
        rate = rate && std::abs(s.traj.dt - 1.0 / cfg.motion.rate_hz) < 1e-12;
    }
    check(limits, "every motion within its velocity / acceleration limits");
    check(rest, "every motion starts and ends at rest (gripper acts on a still arm)");
    check(rate, "trajectories sampled at the control rate");
    check(plan.steps[8].stats.peak_horiz_a <= cfg.motion.stack_horizontal_acc * 1.02,
          "carrying the loose stack respects the sideways-acceleration cap");

    // Execution in simulation.
    SimServoRobot robot(q0, 0.02);
    SimGraspGripper gripper(cfg.gripper);
    std::atomic<bool> stop{false};
    bool ran = true;
    try {
        const auto rep = executePlan(plan, cfg, robot, gripper, stop);
        ran = rep.size() == plan.steps.size();
    } catch (const std::exception& e) {
        std::printf("       %s\n", e.what());
        ran = false;
    }
    check(ran, "simulated execution completes every step");

    // A gripper that never catches anything must stop the run.
    class Empty final : public GraspGripper {
    public:
        std::string name() const override { return "empty"; }
        GripResult moveTo(double w, double) override { return {false, w}; }
    } empty;
    SimServoRobot robot2(q0, 0.02);
    TaskConfig checked = cfg;
    checked.gripper.check_grasp = true;
    bool threw = false;
    try {
        executePlan(plan, checked, robot2, empty, stop);
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw, "a missed grasp aborts the run (check_grasp on)");
    TaskConfig unchecked = cfg;
    unchecked.gripper.check_grasp = false;
    SimServoRobot robot2b(q0, 0.02);
    bool ran_unchecked = true;
    try {
        executePlan(plan, unchecked, robot2b, empty, stop);
    } catch (const std::exception& e) {
        ran_unchecked = std::string(e.what()).find("caught") == std::string::npos &&
              std::string(e.what()).find("wide") == std::string::npos;
    }
    check(ran_unchecked, "with check_grasp off, an empty close is not treated as a failure");

    // A press that doesn't push the block down (stuck on the studs) must stop the run.
    class Stuck final : public ServoRobot {
    public:
        explicit Stuck(const Joints& q) : sim_(q, 0.02) {}
        std::string name() const override { return "stuck"; }
        Joints q() override { return sim_.q(); }
        void servo(const Joints& q, double dt, double la, double g) override { sim_.servo(q, dt, la, g); }
        void servoStop() override {}
        bool pressDown(const PressAction&, const std::atomic<bool>&, PressResult& r) override {  // didn't move
            r.reason = "stalled at max force";
            return true;
        }
    private:
        SimServoRobot sim_;
    } stuck(q0);
    threw = false;
    std::string why;
    try {
        executePlan(plan, cfg, stuck, gripper, stop);
    } catch (const std::exception& e) {
        threw = true;
        why = e.what();
    }
    check(threw && why.find("seated") != std::string::npos, "a block that does not seat aborts the run");

    stop = true;
    SimServoRobot robot3(q0, 0.02);
    threw = false;
    try {
        executePlan(plan, cfg, robot3, gripper, stop);
    } catch (const std::exception&) {
        threw = true;
    }
    check(threw, "the stop flag (Ctrl-C) aborts the run");

    // Bad inputs are refused before anything moves.
    Scene bad = sc;
    bad.box.xy = {-0.10, 0.25};
    threw = false;
    try { planPickPlace(cfg, cal, bad, q0, k); } catch (const std::exception&) { threw = true; }
    check(threw, "an object outside the calibrated workspace is refused");
    TaskConfig low = cfg;
    low.motion.single_tip_above_bottom = 0.001;  // fingertips would close onto the table
    threw = false;
    std::string why2;
    try { planPickPlace(low, cal, sc, q0, k); } catch (const std::exception& e) { threw = true; why2 = e.what(); }
    check(threw && why2.find("table") != std::string::npos, "a grasp whose closing fingers would reach the table is refused");
    TaskConfig small = cfg;
    small.box.inner_x = small.box.inner_y = 0.06;
    small.box.check_fit = true;
    threw = false;
    try { planPickPlace(small, cal, sc, q0, k); } catch (const std::exception&) { threw = true; }
    check(threw, "a box too small for the stack and open fingers is refused");

    // Real-time loop timing at the configured rate (first motion only).
    Plan one;
    one.steps.push_back(plan.steps[1]);
    SimServoRobot rt(q0, 0.02, /*realtime=*/true);
    std::atomic<bool> go{false};
    const auto rep = executePlan(one, cfg, rt, gripper, go);
    std::printf("       real-time loop: %.1f Hz mean, worst period %.2f ms\n", rep[0].mean_rate_hz, rep[0].worst_period_ms);
    check(std::abs(rep[0].mean_rate_hz - cfg.motion.rate_hz) < 0.03 * cfg.motion.rate_hz && cfg.motion.rate_hz >= 60,
          "control loop runs at the configured rate (>= 60 Hz)");
}

void testMultiPlan(const CalibrationData& cal, const TaskConfig& file_cfg) {
    // Slot-grid variant (the file may say "all at the centre").
    TaskConfig cfg = file_cfg;
    cfg.box.slot_pitch = 0.12;
    cfg.box.drop_height = -1;
    UrKinematics k;
    Pose tcp;
    tcp.position = cal.tcp_offset;
    const Joints seed = toJoints(cal.recorded_joints.front());
    Pose start;
    start.position = {-0.43, -0.10, cal.workspace.min.z() + 0.25};
    start.rotation = toolDown(toolYaw((k.flange(seed) * tcp).rotation));
    const Joints q0 = *k.inverse(start * tcp.inverse(), seed);

    const auto sc = loadMultiScene("config/scenes/four_grid.json");
    check(isMultiScene("config/scenes/four_grid.json") && !isMultiScene("config/scenes/layout1.json"),
          "scene files are told apart by their \"blocks\" list");
    check(sc.blocks.size() == 4 && sc.blocks[0].color == "red", "four-block scene loads with colours");

    Plan plan;
    bool ok = true;
    try {
        plan = planMultiPickPlace(cfg, cal, sc, q0, k);
    } catch (const std::exception& e) {
        ok = false;
        std::printf("       %s\n", e.what());
    }
    check(ok, "four-block plan is valid on the real calibration");
    if (!ok) return;
    check(plan.steps.size() == 1 + 4 * 4 + 1, "open + 4 x (approach, grasp, carry, release) + retreat");
    int grasps = 0, presses = 0;
    for (const auto& st : plan.steps) {
        grasps += st.kind == PlanStep::Kind::Grip && st.grip.expect_object;
        presses += st.kind == PlanStep::Kind::Press;
    }
    check(grasps == 4 && presses == 0, "four grasps, no pressing");

    // Each block is released at its own slot, a slot pitch apart.
    const auto slots = boxSlots(cfg.box, sc.box, 4);
    bool at_slots = true;
    for (int i = 0; i < 4; ++i) {
        const auto& rel = plan.steps[1 + 4 * i + 3];
        at_slots &= rel.kind == PlanStep::Kind::Grip && (rel.grip.tcp.position.head<2>() - slots[i]).norm() < 1e-3;
    }
    check(at_slots, "each block is released over its box slot");
    check(std::abs((slots[0] - slots[1]).norm() - cfg.box.slot_pitch) < 1e-9, "slots are slot_pitch apart");

    // Ends where it started.
    check(maxAbsDiff(plan.steps.back().traj.q.back(), q0) < 1e-3, "retreat returns to the start configuration");

    // Runs in simulation with every grasp caught.
    SimServoRobot robot(q0, 0.02);
    SimGraspGripper gripper(cfg.gripper);
    std::atomic<bool> stop{false};
    bool ran = true;
    try {
        executePlan(plan, cfg, robot, gripper, stop);
    } catch (const std::exception& e) {
        ran = false;
        std::printf("       %s\n", e.what());
    }
    check(ran, "four-block plan executes in simulation");

    // Blocks too close together for the open fingers are refused.
    auto bad = sc;
    bad.blocks[1].pick.xy = bad.blocks[0].pick.xy + Eigen::Vector2d(0.05, 0.0);
    bool refused = false;
    try {
        planMultiPickPlace(cfg, cal, bad, q0, k);
    } catch (const std::exception& e) {
        refused = std::string(e.what()).find("apart") != std::string::npos;
    }
    check(refused, "blocks closer than the open fingers need are refused");

    // A slot used twice is refused.
    auto dup = sc;
    dup.blocks[0].slot = dup.blocks[1].slot = 2;
    refused = false;
    try {
        planMultiPickPlace(cfg, cal, dup, q0, k);
    } catch (const std::exception& e) {
        refused = std::string(e.what()).find("twice") != std::string::npos;
    }
    check(refused, "a box slot used twice is refused");

    // Shared drop spot, dropped from a height: every release over the box
    // centre with the fingertips drop_height above the table.
    TaskConfig drop = file_cfg;
    drop.box.slot_pitch = 0.0;
    drop.box.drop_height = 0.075;
    ok = true;
    try {
        plan = planMultiPickPlace(drop, cal, sc, q0, k);
    } catch (const std::exception& e) {
        ok = false;
        std::printf("       %s\n", e.what());
    }
    check(ok, "drop-from-height plan is valid");
    if (!ok) return;
    bool dropped = true;
    for (int i = 0; i < 4; ++i) {
        const auto& rel = plan.steps[1 + 4 * i + 3];
        dropped &= (rel.grip.tcp.position.head<2>() - sc.box.xy).norm() < 1e-3 &&
                   std::abs(rel.grip.tcp.position.z() - rel.grip.table_z - 0.075) < 1e-3;
    }
    check(dropped, "every block is released over the box centre, 75 mm above the table");

    // Box (turned 90 degrees) on one grid cell, blocks on the cells right next to it
    // (150 / 200 mm away): the open fingers clear its walls; inside its outline: refused.
    auto grid = sc;
    grid.box.xy = {-0.535, -0.33};
    grid.box.yaw = M_PI / 2;
    const Eigen::Vector2d around[4] = {{-0.535, -0.48}, {-0.535, -0.18}, {-0.335, -0.33}, {-0.335, -0.48}};
    for (int i = 0; i < 4; ++i) grid.blocks[i].pick = {around[i], (i % 2) * M_PI / 2};
    ok = true;
    try {
        planMultiPickPlace(drop, cal, grid, q0, k);
    } catch (const std::exception& e) {
        ok = false;
        std::printf("       %s\n", e.what());
    }
    check(ok, "blocks on the grid cells next to the box are allowed");
    grid.blocks[0].pick.xy = {-0.535, -0.40};
    refused = false;
    try {
        planMultiPickPlace(drop, cal, grid, q0, k);
    } catch (const std::exception& e) {
        refused = std::string(e.what()).find("box wall") != std::string::npos;
    }
    check(refused, "a block whose open fingers would hit the box wall is refused");
}

}  // namespace

int main() {
    testKinematics();
    testProfiles();
    testMotionGeometry();
    if (std::filesystem::exists("calibration.json") && std::filesystem::exists("config/pick_place.json")) {
        const auto cal = loadCalibration("calibration.json");
        testCalibrationAgreement(cal);
        const auto cfg = loadTaskConfig("config/pick_place.json");
        testFingerModel(cfg);
        testPlan(cal, cfg);
        testMultiPlan(cal, cfg);
    } else {
        std::printf("[SKIP] calibration.json / config/pick_place.json not found (run from the repo root)\n");
    }
    std::printf("%s (%d failure%s)\n", g_failures ? "FAILED" : "ALL PASSED", g_failures, g_failures == 1 ? "" : "s");
    return g_failures ? 1 : 0;
}
