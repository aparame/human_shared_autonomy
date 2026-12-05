// pick_place: model-based pick and place on the UR5.
//
//   block A  ->  on top of block B  ->  the A+B stack  ->  into the box
//
// Inputs: object positions (scene file or flags); sizes come from the config.
// The full task is planned and checked first; then a fixed-rate servo loop
// (>= 60 Hz, default 125 Hz) streams the smooth joint trajectory.

#include "sac/calibration_io.hpp"
#include "sac/pick_place.hpp"
#include "sac/pnp_exec.hpp"
#include "sac/term_ui.hpp"
#ifdef SAC_HAVE_UR_RTDE
#include "sac/ur_rtde_robot.hpp"
#endif

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>

namespace {

namespace ui = sac::ui;
using sac::Joints;
using sac::Pose;

std::atomic<bool> g_stop{false};
void onSigint(int) { g_stop = true; }

struct Options {
    std::string ip;
    bool sim{false};
    bool realtime_sim{true};
    std::string calib{"calibration.json"};
    std::string config{"config/pick_place.json"};
    std::string scene_file;
    std::optional<sac::ObjectPose> a, b, box;
    std::optional<double> rate;
    double speed{1.0};
    bool plan_only{false};
    bool yes{false};
    std::string csv;
    bool gripper{true};
    std::string gripper_port;
};

void usage() {
    std::cout <<
        "Usage: pick_place (--ip <robot-ip> | --sim) (--scene <file> | --block-a X Y YAW --block-b X Y YAW --box X Y YAW)\n"
        "  positions are object centres in the robot base frame [m], yaw in degrees\n"
        "  a scene with a \"blocks\" list is the multi-block task (each block to the box or a table spot);\n"
        "  one with block_a / block_b is the stacking task (A pressed onto B, the stack into the box)\n"
        "  --calib <file>      calibration (default calibration.json)\n"
        "  --config <file>     sizes, limits, gripper (default config/pick_place.json)\n"
        "  --rate <hz>         control rate, >= 60 (default from config, 125)\n"
        "  --speed <0..1>      scale all speed limits (acc by speed^2, jerk by speed^3)\n"
        "  --plan-only         plan, print and stop (no motion)\n"
        "  --csv <file>        write the planned trajectory (for tools/plot_trajectory.py)\n"
        "  --yes               don't ask before moving\n"
        "  --fast              with --sim: don't pace the loop in real time\n"
        "  --gripper-port <dev>  Robotiq RS-485 adapter (default as in calibrate_workspace)\n"
        "  --no-gripper        real arm, simulated gripper (dry run without objects)\n";
}

Options parse(int argc, char** argv) {
    Options o;
    auto need = [&](int i, int n) {
        if (i + n >= argc) throw std::invalid_argument(std::string("missing value for ") + argv[i]);
    };
    auto obj = [&](int& i) {
        need(i, 3);
        sac::ObjectPose p;
        p.xy = {std::stod(argv[i + 1]), std::stod(argv[i + 2])};
        p.yaw = std::stod(argv[i + 3]) * M_PI / 180.0;
        i += 3;
        return p;
    };
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--ip") { need(i, 1); o.ip = argv[++i]; }
        else if (a == "--sim") o.sim = true;
        else if (a == "--fast") o.realtime_sim = false;
        else if (a == "--calib") { need(i, 1); o.calib = argv[++i]; }
        else if (a == "--config") { need(i, 1); o.config = argv[++i]; }
        else if (a == "--scene") { need(i, 1); o.scene_file = argv[++i]; }
        else if (a == "--block-a") o.a = obj(i);
        else if (a == "--block-b") o.b = obj(i);
        else if (a == "--box") o.box = obj(i);
        else if (a == "--rate") { need(i, 1); o.rate = std::stod(argv[++i]); }
        else if (a == "--speed") { need(i, 1); o.speed = std::stod(argv[++i]); }
        else if (a == "--plan-only") o.plan_only = true;
        else if (a == "--yes") o.yes = true;
        else if (a == "--csv") { need(i, 1); o.csv = argv[++i]; }
        else if (a == "--no-gripper") o.gripper = false;
        else if (a == "--gripper-port") { need(i, 1); o.gripper_port = argv[++i]; }
        else if (a == "-h" || a == "--help") { usage(); std::exit(0); }
        else throw std::invalid_argument("unknown argument " + a);
    }
    if (o.sim == !o.ip.empty()) throw std::invalid_argument("give exactly one of --ip <robot-ip> or --sim");
    const bool flags = o.a || o.b || o.box;
    if (flags == !o.scene_file.empty()) throw std::invalid_argument("give either --scene or all of --block-a/--block-b/--box");
    if (flags && !(o.a && o.b && o.box)) throw std::invalid_argument("--block-a, --block-b and --box are all needed");
    if (o.speed <= 0.0 || o.speed > 1.0) throw std::invalid_argument("--speed must be in (0, 1]");
    return o;
}

std::string f1(double v) {
    if (std::abs(v) < 0.05) v = 0.0;
    std::ostringstream s;
    s << std::fixed << std::setprecision(1) << v;
    return s.str();
}
std::string f2(double v) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(2) << v;
    return s.str();
}

// Where the simulated arm starts: above the middle of the workspace, tool
// down, in the same arm configuration the calibration was recorded in.
Joints simStart(const sac::CalibrationData& cal, const sac::UrKinematics& kin) {
    if (cal.recorded_joints.empty()) throw std::runtime_error("calibration has no recorded joints to seed the sim");
    const Joints seed = sac::toJoints(cal.recorded_joints.front());
    Pose tcp;
    tcp.position = cal.tcp_offset;
    const Eigen::Vector3d c = 0.5 * (cal.workspace.min + cal.workspace.max);
    Pose target;
    target.position = {c.x(), c.y(), std::min(cal.workspace.max.z(), cal.workspace.min.z() + 0.25)};
    target.rotation = sac::toolDown(sac::toolYaw((kin.flange(seed) * tcp).rotation));
    const auto q = kin.inverse(target * tcp.inverse(), seed);
    if (!q) throw std::runtime_error("cannot reach the simulated start pose");
    return *q;
}

void printPlan(const sac::Plan& plan) {
    std::cout << '\n' << ui::bold(ui::cyan("── PLAN ")) << ui::cyan("──────────────────────────────────────────────────────────") << '\n';
    std::cout << ui::dim("   #  step                              time   peak v    peak a   joint v  joint a   z range") << '\n';
    int n = 0;
    for (const auto& s : plan.steps) {
        std::ostringstream l;
        l << "   " << std::setw(2) << ++n << "  " << std::left << std::setw(32) << s.label << std::right;
        if (s.kind == sac::PlanStep::Kind::Press) {
            l << ui::dim("  push down " + f1(s.press.force) + "→" + f1(s.press.max_force) + " N, seat after " +
                         f1(s.press.seat_travel * 1e3) + " mm, ≤ " + f1(s.press.max_travel * 1e3) + " mm, ") +
                     ui::dim(f2(s.stats.duration) + " s in position mode");
        } else if (s.kind == sac::PlanStep::Kind::Grip) {
            const auto& g = s.grip;
            l << ui::dim("  " + f1(g.from_width * 1e3) + " → " + f1(g.final_width * 1e3) + " mm in " + f2(g.duration) +
                         " s, fingertips " + f1((g.tip_z_before - g.table_z) * 1e3) + " → " +
                         f1((g.tip_z_after - g.table_z) * 1e3) + " mm above table" +
                         (g.expect_object ? "  (expects an object; commands " + f1(g.width * 1e3) + " mm)" : ""));
        } else {
            const auto& st = s.stats;
            l << std::setw(6) << f2(st.duration) << " s" << std::setw(7) << f2(st.peak_lin_v) << " m/s"
              << std::setw(6) << f2(st.peak_lin_a) << " m/s²" << std::setw(6) << f2(st.peak_joint_v) << " r/s"
              << std::setw(6) << f2(st.peak_joint_a) << " r/s²  " << f1(st.min_z * 1e3) << " … " << f1(st.max_z * 1e3)
              << " mm";
            if (st.time_scale > 1.001) l << ui::dim("  (slowed ×" + f2(st.time_scale) + ")");
        }
        std::cout << l.str() << '\n';
    }
    std::cout << "   " << ui::bold("total " + f2(plan.motionTime() + plan.gripperTime()) + " s") << ui::dim("  (arm " +
              f2(plan.motionTime()) + " s + gripper " + f2(plan.gripperTime()) + " s)") << '\n';
}

void writeCsv(const sac::Plan& plan, const sac::TaskConfig& cfg, const std::string& path) {
    std::ofstream f(path);
    if (!f) throw std::runtime_error("cannot write " + path);
    // tip_above_table: real fingertips; low_above_table: lowest point incl. a held object
    f << "t,step,label,q0,q1,q2,q3,q4,q5,x,y,z,vx,vy,vz,width,tip_above_table,low_above_table\n" << std::setprecision(9);
    double t0 = 0.0;
    int idx = 0;
    const double dt = 1.0 / cfg.motion.rate_hz;
    sac::Joints last_q{};
    double hang = 0.0;
    for (const auto& s : plan.steps) {
        ++idx;
        if (s.kind == sac::PlanStep::Kind::Grip) {
            const auto& g = s.grip;
            const int n = std::max(2, static_cast<int>(std::ceil(g.duration / dt)) + 1);
            const auto& p = g.tcp.position;
            // While closing on an object the hang is set by the step that follows.
            for (int i = 0; i < n; ++i) {
                const double frac = n > 1 ? static_cast<double>(i) / (n - 1) : 1.0;
                const double w = g.from_width + frac * (g.final_width - g.from_width);
                const double tip = p.z() + sac::fingertipRise(cfg.gripper, w) - g.table_z;
                const double low = hang > 0 ? std::min(tip, p.z() - hang - g.table_z) : tip;
                f << t0 + i * dt << ',' << idx << ",\"" << s.label << "\"";
                for (double x : last_q) f << ',' << x;
                f << ',' << p.x() << ',' << p.y() << ',' << p.z() << ",0,0,0," << w << ',' << tip << ',' << low << '\n';
            }
            t0 += (n - 1) * dt + dt;
            continue;
        }
        hang = s.hang_below_tcp;
        const double rise = sac::fingertipRise(cfg.gripper, s.width);
        for (std::size_t i = 0; i < s.traj.q.size(); ++i) {
            const auto& q = s.traj.q[i];
            const auto& p = s.traj.tcp[i].position;
            const auto& v = s.traj.tcp_vel[i];
            const double table = plan.table.heightAt(p.x(), p.y());
            const double tip = p.z() + rise - table;
            const double low = hang > 0 ? std::min(tip, p.z() - hang - table) : tip;
            f << t0 + i * s.traj.dt << ',' << idx << ",\"" << s.label << "\"";
            for (double x : q) f << ',' << x;
            f << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << v.x() << ',' << v.y() << ',' << v.z() << ','
              << s.width << ',' << tip << ',' << low << '\n';
        }
        last_q = s.traj.q.back();
        t0 += s.traj.duration() + s.traj.dt;
    }
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    try {
        o = parse(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n\n";
        usage();
        return 2;
    }
    std::signal(SIGINT, onSigint);

    std::unique_ptr<sac::ServoRobot> robot;
    try {
        auto cfg = sac::loadTaskConfig(o.config);
        if (o.rate) cfg.motion.rate_hz = *o.rate;
        if (cfg.motion.rate_hz < 60.0) throw std::runtime_error("control rate must be >= 60 Hz");
        for (auto* l : {&cfg.motion.cart.linear, &cfg.motion.cart.angular}) {
            l->v *= o.speed;
            l->a *= o.speed * o.speed;
            l->j *= o.speed * o.speed * o.speed;
        }
        cfg.motion.joint.v *= o.speed;
        cfg.motion.joint.a *= o.speed * o.speed;
        cfg.motion.joint.j *= o.speed * o.speed * o.speed;

        // Dry run without objects: nothing to press against, so the press just
        // moves to the seated height (position mode) instead of pushing.
        if (!o.gripper) cfg.insert.mode = "position";
        const auto cal = sac::loadCalibration(o.calib);
        const sac::UrKinematics kin;
        const bool multi = !o.scene_file.empty() && sac::isMultiScene(o.scene_file);
        sac::Scene scene;
        sac::MultiScene mscene;
        if (multi) mscene = sac::loadMultiScene(o.scene_file);
        else if (!o.scene_file.empty()) scene = sac::loadScene(o.scene_file);
        else scene = {*o.a, *o.b, *o.box};

        std::cout << '\n' << ui::bold("UR5 pick and place") << "  ·  calibration " << o.calib << "  ·  "
                  << f1(cfg.motion.rate_hz) << " Hz\n";

        // --- Connect ------------------------------------------------------------
        Pose tcp;
        tcp.position = cal.tcp_offset;
        if (o.sim) {
            robot = std::make_unique<sac::SimServoRobot>(simStart(cal, kin), 0.02, o.realtime_sim);
            std::cout << "   " << ui::inverse(ui::yellow(" SIMULATION ")) << ' ' << ui::yellow("No hardware moves.") << '\n';
        } else {
#ifdef SAC_HAVE_UR_RTDE
            robot = std::make_unique<sac::UrServoRobot>(o.ip);
            if (const auto f = robot->fault(); !f.empty()) throw std::runtime_error("robot not ready: " + f);
            robot->setTcp(tcp);
            // The plan uses the nominal UR5 model; make sure it agrees with the controller here.
            if (const auto ctrl = robot->controllerTcp()) {
                const double err = ((kin.flange(robot->q()) * tcp).position - ctrl->position).norm();
                if (err > 0.015) throw std::runtime_error("kinematic model is off by " + f1(err * 1e3) + " mm here");
                (err > 0.003 ? ui::warn : ui::ok)("Kinematic model vs controller: " + f1(err * 1e3) + " mm");
            }
#else
            throw std::runtime_error("built without ur_rtde; only --sim is available");
#endif
        }
        ui::ok("Arm: " + robot->name());

        // --- Plan -----------------------------------------------------------------
        const Joints q0 = robot->q();
        const auto plan = multi ? sac::planMultiPickPlace(cfg, cal, mscene, q0, kin)
                                : sac::planPickPlace(cfg, cal, scene, q0, kin);
        ui::ok("Plan valid: reachable, inside the calibrated workspace, within every speed / acceleration / jerk limit");
        if (multi) {
            std::ostringstream l;
            l << mscene.blocks.size() << " blocks, in order:";
            for (const auto& b : mscene.blocks) l << ' ' << b.color;
            l << "  ·  grip " << f1(sac::singleTipAboveBottom(cfg) * 1e3) << " mm above the block bottom";
            ui::para(ui::dim(l.str()));
        } else {
            ui::para(ui::dim("grip heights above block bottom: single " + f1(sac::singleTipAboveBottom(cfg) * 1e3) +
                             " mm, stack " + f1(sac::stackTipAboveBottom(cfg) * 1e3) + " mm"));
        }
        printPlan(plan);
        if (!o.csv.empty()) {
            writeCsv(plan, cfg, o.csv);
            ui::ok("Trajectory written to " + o.csv);
        }
        if (o.plan_only) return 0;

        // --- Gripper ------------------------------------------------------------
        std::unique_ptr<sac::GraspGripper> gripper;
        if (o.sim || !o.gripper) {
            gripper = std::make_unique<sac::SimGraspGripper>(cfg.gripper, o.sim && o.realtime_sim);
            if (!o.sim) ui::warn("--no-gripper: grasps are simulated; run this without objects on the table.");
        } else {
            sac::RobotiqSerialConfig gc;
            if (!o.gripper_port.empty()) gc.port = o.gripper_port;
            std::cout << "   Connecting to gripper on " << gc.port << "...\n";
            gripper = std::make_unique<sac::RobotiqGraspGripper>(gc, cfg.gripper);
        }
        ui::ok("Gripper: " + gripper->name());

        // --- Go -------------------------------------------------------------------
        if (!o.sim && !o.yes) {
            std::cout << '\n';
            ui::para(ui::yellow("The arm will move on its own. Keep the area clear and a hand on the E-stop.\n") +
                     "Ctrl-C stops it at any time.");
            std::cout << "   " << ui::bold("Type 'yes' to start:") << ' ' << std::flush;
            std::string line;
            if (!std::getline(std::cin, line) || line != "yes") {
                ui::warn("Not started.");
                return 1;
            }
        }
        if (const auto note = sac::tryRealtimePriority(); !note.empty() && !o.sim) ui::warn(note);

        std::cout << '\n';
        sac::ExecCallbacks cb;
        cb.step_started = [&](std::size_t i, const sac::PlanStep& s) {
            std::cout << "   " << ui::cyan("▸ ") << std::setw(2) << i + 1 << "  " << s.label << std::flush;
        };
        cb.step_done = [&](std::size_t, const sac::StepReport& r) {
            std::ostringstream l;
            if (r.mean_rate_hz > 0) {
                l << "   " << f2(r.duration) << " s @ " << f1(r.mean_rate_hz) << " Hz, worst period "
                  << f2(r.worst_period_ms) << " ms, max lag " << f2(r.max_tracking_rad * 180 / M_PI) << "°";
                if (r.seat_error != 0.0) l << ", seated within " << f2(std::abs(r.seat_error) * 1e3) << " mm";
            } else if (r.press) {
                l << "   " << r.press->reason << " after " << f1(r.press->travel * 1e3) << " mm at "
                  << f1(r.press->final_force) << " N, seated within " << f2(std::abs(r.seat_error) * 1e3) << " mm";
            } else {
                l << "   " << f2(r.duration) << " s, width " << f1(r.grip.width * 1e3) << " mm"
                  << (r.grip.object ? ", object held" : "");
            }
            std::cout << ui::dim(l.str()) << '\n';
        };
        cb.press_done = [&](std::size_t, const sac::PressResult& pr) {
            std::ofstream f("press_trace.csv");
            f << "t,travel_mm,vz_mm_s,fz_N,force_cmd_N\n";
            for (const auto& x : pr.trace) {
                f << x.t << ',' << x.travel * 1e3 << ',' << x.vz * 1e3 << ',' << x.fz << ',' << x.force_cmd << '\n';
            }
        };
        sac::executePlan(plan, cfg, *robot, *gripper, g_stop, cb);
        std::cout << '\n';
        ui::ok(multi ? "Done: every block is in place." : "Done: the stack is in the box.");
        return 0;
    } catch (const std::exception& e) {
        std::cout << '\n';
        ui::error(std::string("Error: ") + e.what());
        return 1;
    }
}
