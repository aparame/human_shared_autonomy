// calibrate_workspace: interactive TCP / table / workspace calibration.
//
// You position the arm with the keyboard (default) or by hand in freedrive
// (--input freedrive), and press Enter to record each point.
//   1. TCP pivot : touch ONE fixed point with the fingertips from N orientations.
//   2. Table     : touch the table with the TCP at N spread-out spots.
//   3. Boundary  : move the TCP to the corners of the usable area.
//   4. Ceiling   : raise the TCP to the highest height the task needs.
//   5. (optional): robot hovers over the box corners so you can eyeball it.
// Result: a JSON file read later by the pick-and-place controller.
//
// Hold Space to close the gripper (Robotiq 2F on USB-RS485), release to open.

#include "sac/calibration.hpp"
#include "sac/calibration_io.hpp"
#include "sac/gripper.hpp"
#include "sac/keyboard_jog.hpp"
#include "sac/progress.hpp"
#include "sac/sim_robot.hpp"
#include "sac/term_ui.hpp"
#ifdef SAC_HAVE_UR_RTDE
#include "sac/ur_rtde_robot.hpp"
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using Eigen::Vector3d;
using sac::CalibPhase;
using sac::Pose;
using sac::RobotInterface;
using sac::Sample;
namespace ui = sac::ui;

// ---------------------------------------------------------------------------
// Options
// ---------------------------------------------------------------------------
enum class InputMode { Keyboard, Freedrive };

struct Options {
    std::string ip;
    bool sim{false};
    bool auto_confirm{false};  // sim only: scripted operator, never waits
    InputMode input{InputMode::Keyboard};
    std::string out{"calibration.json"};
    std::optional<Vector3d> known_tcp;
    Vector3d tcp_guess{0.0, 0.0, 0.15};
    std::optional<double> ceiling_z;
    int pivot_poses{6};
    int table_points{5};
    int boundary_points{4};
    sac::WorkspaceParams params;
    double joint_pad_deg{10.0};
    bool verify{false};
    // Unfinished-run autosave: ask / always resume / always start over.
    enum class Resume { Ask, Yes, No } resume{Resume::Ask};
    // Gripper
    bool gripper{true};
    bool gripper_port_given{false};
    bool gripper_toggle{false};
    sac::RobotiqSerialConfig gripper_cfg;
};

void printUsage() {
    const sac::RobotiqSerialConfig g;
    std::cout <<
        "Usage: calibrate_workspace (--ip <robot-ip> | --sim [--auto]) [options]\n"
        "  --input keyboard|freedrive  how you position the arm (default keyboard)\n"
        "  --out <file>            output JSON (default calibration.json)\n"
        "  --tcp <x> <y> <z>       known TCP offset in metres; skips pivot step\n"
        "  --tcp-guess <x> <y> <z> rough TCP used while rotating in the pivot step\n"
        "                          (keyboard mode; default 0 0 0.15)\n"
        "  --pivot-poses <n>       orientations for pivot calibration (default 6, min 4)\n"
        "  --table-points <n>      table touch points (default 5, min 3)\n"
        "  --boundary-points <n>   workspace corner points (default 4, min 3)\n"
        "  --ceiling-z <z>         max TCP z in metres; skips ceiling step\n"
        "  --xy-margin <m>         shrink x/y bounds inward (default 0.01)\n"
        "  --z-margin <m>          min clearance above table (default 0.003)\n"
        "  --joint-pad-deg <deg>   padding on the joint envelope (default 10)\n"
        "  --verify                hover over workspace corners after calibrating\n"
        "  --resume / --fresh      continue / ignore an unfinished run without asking\n"
        "                          (progress is autosaved to <out>.progress.json)\n"
        "  --sim                   simulated robot (keyboard practice)\n"
        "  --auto                  with --sim: scripted operator, full dry run\n"
        "Gripper (hold Space = closed, release = open):\n"
        "  --gripper-port <dev>    Robotiq 2F RS-485 adapter\n"
        "                          (default " << g.port << ")\n"
        "  --gripper-slave <id>    Modbus slave id (default 9)\n"
        "  --gripper-toggle        Space toggles instead of hold-to-close\n"
        "  --no-gripper            do not use a gripper\n";
}

Vector3d read3(char** argv, int& i) {
    Vector3d v(std::stod(argv[i + 1]), std::stod(argv[i + 2]), std::stod(argv[i + 3]));
    i += 3;
    return v;
}

Options parseArgs(int argc, char** argv) {
    Options o;
    auto need = [&](int i, int n) {
        if (i + n >= argc) throw std::invalid_argument(std::string("Missing value for ") + argv[i]);
    };
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--ip") { need(i, 1); o.ip = argv[++i]; }
        else if (a == "--sim") o.sim = true;
        else if (a == "--auto") o.auto_confirm = true;
        else if (a == "--input") {
            need(i, 1);
            const std::string m = argv[++i];
            if (m == "keyboard") o.input = InputMode::Keyboard;
            else if (m == "freedrive") o.input = InputMode::Freedrive;
            else throw std::invalid_argument("--input must be keyboard or freedrive");
        }
        else if (a == "--out") { need(i, 1); o.out = argv[++i]; }
        else if (a == "--tcp") { need(i, 3); o.known_tcp = read3(argv, i); }
        else if (a == "--tcp-guess") { need(i, 3); o.tcp_guess = read3(argv, i); }
        else if (a == "--ceiling-z") { need(i, 1); o.ceiling_z = std::stod(argv[++i]); }
        else if (a == "--pivot-poses") { need(i, 1); o.pivot_poses = std::stoi(argv[++i]); }
        else if (a == "--table-points") { need(i, 1); o.table_points = std::stoi(argv[++i]); }
        else if (a == "--boundary-points") { need(i, 1); o.boundary_points = std::stoi(argv[++i]); }
        else if (a == "--xy-margin") { need(i, 1); o.params.xy_margin = std::stod(argv[++i]); }
        else if (a == "--z-margin") { need(i, 1); o.params.z_margin = std::stod(argv[++i]); }
        else if (a == "--joint-pad-deg") { need(i, 1); o.joint_pad_deg = std::stod(argv[++i]); }
        else if (a == "--verify") o.verify = true;
        else if (a == "--resume") o.resume = Options::Resume::Yes;
        else if (a == "--fresh") o.resume = Options::Resume::No;
        else if (a == "--gripper-port") { need(i, 1); o.gripper_cfg.port = argv[++i]; o.gripper_port_given = true; }
        else if (a == "--gripper-slave") {
            need(i, 1);
            const int id = std::stoi(argv[++i]);
            if (id < 0 || id > 247) throw std::invalid_argument("--gripper-slave must be 0..247");
            o.gripper_cfg.slave_id = static_cast<std::uint8_t>(id);
        }
        else if (a == "--gripper-toggle") o.gripper_toggle = true;
        else if (a == "--no-gripper") o.gripper = false;
        else if (a == "-h" || a == "--help") { printUsage(); std::exit(0); }
        else throw std::invalid_argument("Unknown argument: " + a);
    }
    if (!o.sim && o.ip.empty()) throw std::invalid_argument("Give --ip <robot-ip> or --sim");
    if (o.sim && !o.ip.empty()) throw std::invalid_argument("Give either --ip or --sim, not both");
    if (o.auto_confirm && !o.sim) throw std::invalid_argument("--auto is only allowed with --sim");
    if (o.pivot_poses < 4 || o.table_points < 3 || o.boundary_points < 3)
        throw std::invalid_argument("Too few points requested (pivot>=4, table>=3, boundary>=3)");
    return o;
}

// ---------------------------------------------------------------------------
// Formatting
// ---------------------------------------------------------------------------
std::string num(double v, int prec, int width = 0) {
    if (std::abs(v) < 0.5 * std::pow(10.0, -prec)) v = 0.0;  // never print "-0.0"
    std::ostringstream s;
    s << std::fixed << std::setprecision(prec) << std::setw(width) << v;
    return s.str();
}

// [x, y, z] in millimetres, e.g. "x  450.0  y  -12.3  z  300.0 mm"
std::string mm(const Vector3d& v) {
    return "x " + num(v.x() * 1e3, 1, 7) + "  y " + num(v.y() * 1e3, 1, 7) + "  z " + num(v.z() * 1e3, 1, 7) + " mm";
}

// ---------------------------------------------------------------------------
// Gripper
// ---------------------------------------------------------------------------
std::unique_ptr<sac::GripperControl> makeGripper(const Options& o) {
    if (!o.gripper || o.auto_confirm) return nullptr;

    std::unique_ptr<sac::Gripper> g;
    if (o.sim && !o.gripper_port_given) {
        g = std::make_unique<sac::SimGripper>();
    } else {
        try {
            std::cout << "Connecting to gripper on " << o.gripper_cfg.port << " (it may open/close once)...\n";
            g = std::make_unique<sac::RobotiqSerialGripper>(o.gripper_cfg);
        } catch (const std::exception& e) {
            if (o.gripper_port_given) throw;
            ui::warn(std::string("No gripper: ") + e.what());
            ui::para("Continuing without one (Space does nothing). Close the gripper by other means,\n"
                     "or pass --gripper-port <dev>. Use --no-gripper to skip this check.");
            return nullptr;
        }
    }

    sac::KeyStateReader reader;
    if (!o.gripper_toggle) {
        reader = sac::makeX11SpaceReader();
        if (!reader) ui::warn("Can't read the Space key state (no X display), so Space toggles the gripper.");
    }
    auto control = std::make_unique<sac::GripperControl>(std::move(g), std::move(reader));
    ui::ok("Gripper: " + control->name() + (control->holdMode() ? "  (hold Space = closed)" : "  (Space toggles)"));
    return control;
}

// ---------------------------------------------------------------------------
// Operator interaction
// ---------------------------------------------------------------------------
struct Aborted {};

std::string trim(const std::string& s) {
    const auto b = s.find_first_not_of(" \t\r");
    if (b == std::string::npos) return "";
    return s.substr(b, s.find_last_not_of(" \t\r") - b + 1);
}

// Line-based prompt (freedrive mode).
sac::JogResult linePrompt(const std::string& instruction) {
    std::cout << "\n   " << ui::bold(ui::cyan("▸ ")) << ui::bold(instruction) << "\n   "
              << ui::dim("[Enter] record   x undo last   q quit") << " > " << std::flush;
    std::string line;
    if (!std::getline(std::cin, line)) return sac::JogResult::Quit;
    line = trim(line);
    if (line == "q") return sac::JogResult::Quit;
    if (line == "x" || line == "u") return sac::JogResult::Undo;
    return sac::JogResult::Record;
}

// `auto_answer` is what --auto (simulation only) replies.
bool confirm(const Options& o, const std::string& msg, bool auto_answer = true) {
    std::cout << "   " << (msg.empty() ? "" : msg + " ") << ui::bold("Type 'yes' to continue:") << ' ' << std::flush;
    if (o.auto_confirm) { std::cout << "(auto: " << (auto_answer ? "yes" : "no") << ")\n"; return auto_answer; }
    std::string line;
    return std::getline(std::cin, line) && trim(line) == "yes";
}

// Wait until the arm is still, then average a burst of samples so a single
// noisy RTDE packet can't skew the point.
Sample record(RobotInterface& robot, int samples = 20) {
    if (!robot.waitUntilStill(10.0)) ui::warn("Arm did not settle within 10 s; recording anyway.");
    Sample s{robot.tcpPose(), robot.jointPositions()};
    Vector3d sum = s.pose.position;
    for (int i = 1; i < samples; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        sum += robot.tcpPose().position;
    }
    s.pose.position = sum / samples;
    return s;
}

// Make sure the arm can be commanded; waits through a protective stop.
void ensureRobotReady(RobotInterface& robot, const Options& o) {
    if (o.auto_confirm || robot.fault().empty()) return;
    if (!sac::waitForRobot(robot)) throw Aborted{};
}

// Collect samples into `out` until it holds N, with undo. `out` may already
// hold points from a resumed run. `changed` runs after every record / undo
// (it autosaves). Shared by every step.
void collect(RobotInterface& robot, const Options& o, CalibPhase phase, int n, const std::string& instruction,
             sac::GripperControl* gripper, std::vector<Sample>& out, const std::function<void()>& changed,
             const sac::JogLimits& limits = {}) {
    if (static_cast<int>(out.size()) > n) out.resize(static_cast<std::size_t>(n));
    if (static_cast<int>(out.size()) >= n) return;
    robot.beginPhase(phase);
    const bool freedrive = o.input == InputMode::Freedrive && !o.auto_confirm;
    if (freedrive) robot.enableFreedrive();
    const bool wants_closed = phase == CalibPhase::Pivot || phase == CalibPhase::Table;
    if (!out.empty()) ui::ok("Resuming with " + std::to_string(out.size()) + " point(s) already recorded.");

    while (static_cast<int>(out.size()) < n) {
        const std::string m = "Point " + std::to_string(out.size() + 1) + " of " + std::to_string(n) + "  ·  " + instruction;

        sac::JogResult r = sac::JogResult::Record;
        if (o.auto_confirm) {
            std::cout << "   " << ui::cyan("▸ ") << m << ui::dim("  (auto)") << '\n';
        } else if (freedrive) {
            r = linePrompt(m);
        } else {
            r = sac::keyboardJog(robot, limits, m, gripper);
        }

        switch (r) {
            case sac::JogResult::Quit:
                if (freedrive) robot.disableFreedrive();
                throw Aborted{};
            case sac::JogResult::Undo:
                if (out.empty()) {
                    ui::warn("Nothing to undo.");
                } else {
                    out.pop_back();
                    ui::warn("Removed point " + std::to_string(out.size() + 1) + ".");
                    changed();
                }
                break;
            case sac::JogResult::Record: {
                ensureRobotReady(robot, o);
                const Sample s = record(robot);
                ui::ok("Recorded point " + std::to_string(out.size() + 1) + " of " + std::to_string(n) + "   " + mm(s.pose.position));
                if (gripper != nullptr && wants_closed && !gripper->closed()) {
                    ui::warn("The gripper was OPEN for this point. Press X to redo it with the gripper closed.");
                }
                out.push_back(s);
                changed();
                break;
            }
        }
    }
    if (freedrive) robot.disableFreedrive();
}

std::vector<Vector3d> positions(const std::vector<Sample>& v) {
    std::vector<Vector3d> out;
    for (const auto& s : v) out.push_back(s.pose.position);
    return out;
}

std::string nowIso() {
    const std::time_t t = std::time(nullptr);
    std::ostringstream s;
    s << std::put_time(std::localtime(&t), "%Y-%m-%dT%H:%M:%S");
    return s.str();
}

// ---------------------------------------------------------------------------
// Step 1: TCP pivot calibration
// ---------------------------------------------------------------------------
Vector3d stepTcp(RobotInterface& robot, const Options& o, int total, sac::GripperControl* gripper,
                 std::vector<Sample>& samples, const std::function<void()>& changed, double& rms_out) {
    ui::stepBanner(1, total, "TCP pivot calibration");
    ui::para("Fix a sharp pointer (e.g. a screw, tip up) on the table.\n" +
             std::string(gripper != nullptr ? "Hold Space to close the gripper for every point.\n"
                                            : "Close the gripper.\n"));
    // While rotating we need SOME TCP so rotations turn about roughly the
    // fingertip. Freedrive: you rotate by hand, so the flange (zero offset) is fine.
    Pose guess;
    if (o.input == InputMode::Keyboard) {
        guess.position = o.tcp_guess;
        ui::para("Rotations turn about the GUESSED tip " + mm(o.tcp_guess) + ",\n"
                 "so the real tip drifts a little when you tilt. For each point:\n"
                 "  1. tilt 20-30° with I/K/J/L (a DIFFERENT direction each time), spin with U/O\n"
                 "  2. nudge the fingertip back onto the pointer with the arrows / W / S at step 1\n"
                 "  3. press Enter");
    } else {
        ui::para("For each point: put the fingertip centre ON the pointer tip with the wrist\n"
                 "tilted in a different DIRECTION each time (not just spun), then press Enter.");
    }
    ensureRobotReady(robot, o);
    robot.setTcpOffset(guess);
    const Pose guess_inv = guess.inverse();

    constexpr int kMaxAttempts = 3;
    std::optional<sac::PivotResult> best;
    for (int attempt = 1; attempt <= kMaxAttempts; ++attempt) {
        collect(robot, o, CalibPhase::Pivot, o.pivot_poses, "Fingertip ON the pointer, new orientation", gripper,
                samples, changed);
        // The robot reported TCP = flange * guess, so flange = TCP * guess^-1.
        std::vector<Pose> flange;
        for (const auto& s : samples) flange.push_back(s.pose * guess_inv);

        const auto r = sac::solvePivotCalibration(flange);
        std::cout << "\n   " << ui::bold("Pivot result") << '\n'
                  << "     TCP offset (flange)   " << mm(r.tcp_offset) << '\n'
                  << "     pivot point (base)    " << mm(r.pivot_point) << '\n'
                  << "     residual rms / max    " << num(r.rms_residual * 1e3, 2) << " / "
                  << num(r.max_residual * 1e3, 2) << " mm\n"
                  << "     orientation spread    " << num(r.orientation_spread_deg, 1) << "°\n";

        if (!best || r.rms_residual < best->rms_residual) best = r;

        bool ok = true;
        if (r.orientation_spread_deg < 10.0) { ui::warn("Orientations too similar; tilt in more directions."); ok = false; }
        if (r.rms_residual > 1.0e-3) { ui::warn("Residual > 1 mm; was the tip exactly on the pointer?"); ok = false; }
        if (r.tcp_offset.norm() > 0.4) { ui::warn("Offset > 40 cm is implausible."); ok = false; }
        if (ok) { ui::ok("Pivot calibration accepted."); break; }
        if (attempt == kMaxAttempts || !confirm(o, "Quality check failed. Redo the pivot step?", false)) {
            ui::warn("Using the best attempt so far (lowest residual).");
            break;
        }
        samples.clear();
        changed();
    }
    rms_out = best->rms_residual;
    return best->tcp_offset;
}

// If an unfinished run was autosaved, show it and ask whether to continue it.
std::optional<sac::CalibProgress> offerResume(const Options& o, const std::filesystem::path& path,
                                              const std::string& robot_ip) {
    if (o.resume == Options::Resume::No || !std::filesystem::exists(path)) return std::nullopt;
    sac::CalibProgress p;
    try {
        p = sac::loadProgress(path);
    } catch (const std::exception& e) {
        ui::warn("Ignoring unreadable progress file " + path.string() + ": " + e.what());
        return std::nullopt;
    }
    if (p.robot_ip != robot_ip) {
        ui::warn("Progress file " + path.string() + " is from " + p.robot_ip + ", not " + robot_ip + "; starting fresh.");
        return std::nullopt;
    }
    std::cout << '\n';
    ui::ok("Found an unfinished calibration (saved " + p.saved_at + ")");
    ui::para("  " + p.summary(o.table_points, o.boundary_points));
    if (o.resume == Options::Resume::Yes) return p;
    std::cout << "   " << ui::bold("Continue it? [Y/n]") << ' ' << std::flush;
    std::string line;
    if (!std::getline(std::cin, line)) return std::nullopt;
    line = trim(line);
    if (line.empty() || line == "y" || line == "Y" || line == "yes") return p;
    ui::warn("Starting over (the old progress is replaced once you record a point).");
    return std::nullopt;
}

// Stop the gripper thread and disconnect from the robot. ur_rtde's disconnect
// joins its receive threads with no timeout, so a watchdog makes sure the
// program can never hang here (and keep the robot's RTDE registers busy).
void shutdown(std::unique_ptr<RobotInterface>& robot, std::unique_ptr<sac::GripperControl>& gripper, int code) {
    gripper.reset();
    if (!robot) return;
    std::cout << "   " << ui::dim("Disconnecting from " + robot->name() + "...") << std::flush;
    std::thread([code] {
        std::this_thread::sleep_for(std::chrono::seconds(5));
        std::cout << '\n';
        ui::warn("Robot connection did not close within 5 s; exiting anyway.");
        std::cout.flush();
        std::_Exit(code);
    }).detach();
    robot.reset();
    std::cout << ui::dim(" done") << '\n';
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    try {
        o = parseArgs(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n\n";
        printUsage();
        return 2;
    }

    std::unique_ptr<RobotInterface> robot;
    std::unique_ptr<sac::GripperControl> gripper;
    const std::filesystem::path progress_path = sac::progressPathFor(o.out);
    int code = 0;
    try {
        if (o.sim) {
            robot = std::make_unique<sac::SimRobot>(/*scripted=*/o.auto_confirm);
        } else {
#ifdef SAC_HAVE_UR_RTDE
            robot = std::make_unique<sac::UrRtdeRobot>(o.ip);
#else
            std::cerr << "Built without ur_rtde; only --sim is available.\n";
            return 2;
#endif
        }
        std::cout << '\n' << ui::bold("UR workspace calibration") << "  ·  connected to " << ui::bold(robot->name()) << '\n';
        if (o.sim) {
            std::cout << "   " << ui::inverse(ui::yellow(" SIMULATION ")) << ' '
                      << ui::yellow("The real robot and gripper do NOT move. Use --ip <robot-ip> for the real arm.")
                      << '\n';
        }
        gripper = makeGripper(o);

        const int total = o.verify ? 5 : 4;
        if (o.input == InputMode::Keyboard && !o.auto_confirm) {
            std::cout << '\n';
            ui::para(ui::bold("KEYBOARD MODE") + ": each keypress moves the arm one step (at most 3 cm/s).\n" +
                     ui::yellow("Keep the pendant's speed slider low and a hand on the E-stop."));
            sac::printJogHelp(gripper.get());
        }

        // --- Autosave / resume ------------------------------------------------
        sac::CalibProgress prog;
        prog.robot_ip = o.sim ? "sim" : o.ip;
        prog.tcp_guess = o.input == InputMode::Keyboard ? o.tcp_guess : Vector3d::Zero();
        if (!o.auto_confirm) {
            if (auto saved = offerResume(o, progress_path, prog.robot_ip)) {
                // Pivot points are only valid under the TCP they were taken with.
                if (!saved->pivot.empty() && !saved->tcp_offset &&
                    (saved->tcp_guess - prog.tcp_guess).norm() > 1e-9) {
                    Pose was, now;
                    was.position = saved->tcp_guess;
                    now.position = prog.tcp_guess;
                    for (auto& smp : saved->pivot) smp.pose = smp.pose * was.inverse() * now;
                }
                saved->tcp_guess = prog.tcp_guess;
                prog = std::move(*saved);
                // A TCP given on the command line beats a saved one; the saved
                // table / boundary points then no longer apply.
                if (o.known_tcp && prog.tcp_offset && (*prog.tcp_offset - *o.known_tcp).norm() > 1e-6) {
                    ui::warn("--tcp differs from the saved TCP, so the saved table / boundary points are dropped.");
                    prog.table.clear();
                    prog.table_accepted = false;
                    prog.boundary.clear();
                    prog.ceiling.clear();
                }
            }
        }
        auto autosave = [&] {
            if (o.auto_confirm) return;
            prog.saved_at = nowIso();
            try {
                sac::saveProgress(prog, progress_path);
            } catch (const std::exception& e) {
                ui::warn(std::string("Could not autosave progress: ") + e.what());
            }
        };
        ensureRobotReady(*robot, o);

        sac::CalibrationData cal;
        cal.robot_ip = prog.robot_ip;
        cal.timestamp = nowIso();
        cal.params = o.params;

        // --- Step 1: TCP -----------------------------------------------------
        if (o.known_tcp) {
            cal.tcp_offset = *o.known_tcp;
            ui::stepBanner(1, total, "TCP offset (given)");
            ui::ok("Using the known TCP offset " + mm(cal.tcp_offset));
        } else if (prog.tcp_offset) {
            cal.tcp_offset = *prog.tcp_offset;
            cal.tcp_rms_residual = prog.tcp_rms_residual;
            ui::stepBanner(1, total, "TCP pivot calibration (resumed)");
            ui::ok("Using the saved TCP offset " + mm(cal.tcp_offset));
        } else {
            cal.tcp_offset = stepTcp(*robot, o, total, gripper.get(), prog.pivot, autosave, cal.tcp_rms_residual);
        }
        prog.tcp_offset = cal.tcp_offset;
        prog.tcp_rms_residual = cal.tcp_rms_residual;
        autosave();
        Pose tcp;
        tcp.position = cal.tcp_offset;
        ensureRobotReady(*robot, o);
        robot->setTcpOffset(tcp);  // every later point is measured at the real fingertip

        // --- Step 2: table plane --------------------------------------------
        ui::stepBanner(2, total, "Table surface");
        ui::para("Lower the closed fingertips until they JUST touch the table (finish at step 1 = 0.5 mm).\n"
                 "Spread the points over the whole area: corners and middle.");
        // Hard gate: a bad table fit would give a wrong floor, so it is never
        // saved; you redo the step. Soft warnings above 1 deg / 1 mm.
        constexpr double kMaxTiltDeg = 3.0;
        constexpr double kMaxFlatness = 2.0e-3;
        std::vector<Sample>& table = prog.table;
        for (;;) {
            collect(*robot, o, CalibPhase::Table, o.table_points, "Fingertips just touching the table",
                    gripper.get(), table, autosave);
            cal.table_points = positions(table);
            const auto fit = sac::fitPlane(cal.table_points);
            std::cout << "\n   " << ui::bold("Table fit") << "   tilt " << num(fit.plane.tiltDeg(), 2)
                      << "°   flatness rms / max " << num(fit.rms_residual * 1e3, 2) << " / "
                      << num(fit.max_residual * 1e3, 2) << " mm\n";
            if (fit.plane.tiltDeg() > kMaxTiltDeg || fit.max_residual > kMaxFlatness) {
                ui::error("Rejected: tilt > " + num(kMaxTiltDeg, 0) + "° or a point is > " +
                          num(kMaxFlatness * 1e3, 0) + " mm off the plane.");
                ui::para("Probably a point was recorded above the table. Redo this step.");
                if (o.auto_confirm) throw std::runtime_error("table fit rejected in auto mode");
                table.clear();
                prog.table_accepted = false;
                autosave();
                continue;
            }
            if (fit.plane.tiltDeg() > 1.0) ui::warn("Tilt > 1°; check the robot mount.");
            if (fit.rms_residual > 1.0e-3) ui::warn("Flatness > 1 mm; TCP error or uneven table.");
            ui::ok("Table plane accepted.");
            cal.table = fit.plane;
            cal.table_rms_residual = fit.rms_residual;
            prog.table_accepted = true;
            autosave();
            break;
        }

        // From here on, keyboard jogs may not go below the table + margin.
        double table_top = -1e9;
        for (const auto& p : cal.table_points) table_top = std::max(table_top, cal.table.heightAt(p.x(), p.y()));
        sac::JogLimits above_table;
        above_table.floor_z = table_top + o.params.z_margin;

        // --- Step 3: boundary -----------------------------------------------
        ui::stepBanner(3, total, "Workspace boundary");
        ui::para("Move the TCP to each corner of the usable area, a few cm above the table.\n"
                 "Cover every spot the blue cube, red cube and box can be.");
        std::vector<Sample>& boundary = prog.boundary;
        collect(*robot, o, CalibPhase::Boundary, o.boundary_points, "TCP at a corner of the usable area",
                gripper.get(), boundary, autosave, above_table);
        cal.boundary_points = positions(boundary);

        // --- Step 4: ceiling ------------------------------------------------
        double ceiling = 0.0;
        std::vector<Sample>& ceiling_samples = prog.ceiling;
        if (o.ceiling_z) {
            ceiling = *o.ceiling_z;
            ceiling_samples.clear();
            ui::stepBanner(4, total, "Ceiling (given)");
            ui::ok("Using ceiling z = " + num(ceiling * 1e3, 1) + " mm");
        } else {
            ui::stepBanner(4, total, "Ceiling");
            collect(*robot, o, CalibPhase::Ceiling, 1, "Raise the TCP to the highest height the task needs",
                    gripper.get(), ceiling_samples, autosave, above_table);
            ceiling = ceiling_samples.front().pose.position.z();
        }

        // --- Results ----------------------------------------------------------
        cal.workspace = sac::computeWorkspaceBounds(cal.boundary_points, cal.table, ceiling, o.params);
        for (const auto& s : table) cal.recorded_joints.push_back(s.q);
        for (const auto& s : boundary) cal.recorded_joints.push_back(s.q);
        for (const auto& s : ceiling_samples) cal.recorded_joints.push_back(s.q);
        cal.joint_envelope = sac::computeJointEnvelope(cal.recorded_joints, o.joint_pad_deg * M_PI / 180.0);

        const auto& wb = cal.workspace;
        auto range = [](double lo, double hi, int prec, const char* unit) {
            return num(lo, prec, 8) + "  …" + num(hi, prec, 8) + " " + unit;
        };
        std::cout << "\n" << ui::bold(ui::cyan("── RESULT "))
                  << ui::cyan("────────────────────────────────────────────────────────") << '\n'
                  << "   " << ui::bold("TCP offset      ") << mm(cal.tcp_offset) << '\n'
                  << "   " << ui::bold("Workspace box   ") << "x " << range(wb.min.x() * 1e3, wb.max.x() * 1e3, 1, "mm") << '\n'
                  << "                   y " << range(wb.min.y() * 1e3, wb.max.y() * 1e3, 1, "mm") << '\n'
                  << "                   z " << range(wb.min.z() * 1e3, wb.max.z() * 1e3, 1, "mm") << '\n'
                  << "   " << ui::bold("Lowest TCP z    ") << num(cal.minTcpZ() * 1e3, 1) << " mm"
                  << ui::dim("  (table + " + num(o.params.z_margin * 1e3, 1) + " mm)") << '\n'
                  << "   " << ui::bold("Joint envelope  ") << ui::dim("(padded " + num(o.joint_pad_deg, 0) + "°)") << '\n';
        const char* joint_names[] = {"base", "shoulder", "elbow", "wrist 1", "wrist 2", "wrist 3"};
        for (std::size_t j = 0; j < cal.joint_envelope.min.size() && j < 6; ++j) {
            std::cout << "     J" << j << " " << std::left << std::setw(9) << joint_names[j] << std::right
                      << range(cal.joint_envelope.min[j] * 180 / M_PI, cal.joint_envelope.max[j] * 180 / M_PI, 1, "°")
                      << '\n';
        }

        sac::saveCalibration(cal, o.out);
        std::cout << '\n';
        ui::ok("Saved " + o.out);
        std::error_code ec;
        std::filesystem::remove(progress_path, ec);  // finished: nothing to resume

        // --- Step 5: optional verification ----------------------------------
        if (o.verify) {
            ui::stepBanner(5, total, "Verify");
            ui::para("The robot will move at 5 cm/s to hover 1 cm above the workspace floor at each corner.\n" +
                     ui::yellow("Clear the area and keep a hand on the E-stop."));
            if (confirm(o, "")) {
                robot->beginPhase(CalibPhase::Verify);
                const Eigen::Matrix3d R = boundary.front().pose.rotation;
                for (double x : {wb.min.x(), wb.max.x()}) {
                    for (double y : {wb.min.y(), wb.max.y()}) {
                        for (double dz : {0.10, 0.01, 0.10}) {
                            Pose target;
                            target.rotation = R;
                            target.position = Vector3d(x, y, wb.min.z() + dz);
                            if (!robot->isWithinSafetyLimits(target)) {
                                ui::warn("Corner (" + num(x * 1e3, 1) + ", " + num(y * 1e3, 1) +
                                         ") mm violates safety limits; skipping.");
                                break;
                            }
                            ensureRobotReady(*robot, o);
                            robot->moveLinear(target, 0.05, 0.10);
                        }
                    }
                }
                ui::ok("Verification moves done.");
            }
        }
    } catch (const Aborted&) {
        std::cout << '\n';
        ui::warn("Stopped by operator. No calibration written.");
        code = 1;
    } catch (const std::exception& e) {
        std::cout << '\n';
        ui::error(std::string("Error: ") + e.what());
        code = 1;
    }
    if (code != 0 && std::filesystem::exists(progress_path)) {
        ui::para("Recorded points are kept in " + ui::bold(progress_path.string()) +
                 ".\nRun the same command again to continue where you left off.");
    }
    shutdown(robot, gripper, code);
    return code;
}
