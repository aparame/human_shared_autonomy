// jog: a simple keyboard controller for the UR arm (+ Robotiq gripper).
//
// The same discrete-step jogging as calibrate_workspace (each keypress = one
// short moveL), without any calibration steps. With a calibration file the
// TCP is the calibrated fingertip and jogs below the table are refused.
// Enter prints where the fingertip is: handy for measuring where blocks and
// the box sit, for the pick_place scene files.

#include "sac/calibration_io.hpp"
#include "sac/gripper.hpp"
#include "sac/keyboard_jog.hpp"
#include "sac/pick_place.hpp"
#include "sac/pose.hpp"
#include "sac/sim_robot.hpp"
#include "sac/term_ui.hpp"
#include "sac/trajectory.hpp"
#ifdef SAC_HAVE_UR_RTDE
#include "sac/ur_rtde_robot.hpp"
#endif

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

namespace {

namespace ui = sac::ui;

struct Options {
    std::string ip;
    bool sim{false};
    std::string calib{"calibration.json"};
    bool use_calib{true};
    bool floor{true};
    double speed{0.03};
    bool gripper{true};
    bool gripper_port_given{false};
    bool gripper_toggle{true};
    sac::RobotiqSerialConfig gripper_cfg;
};

void usage() {
    std::cout << "Usage: jog (--ip <robot-ip> | --sim) [options]\n"
                 "  --calib <file>        TCP + table from this calibration (default calibration.json)\n"
                 "  --no-calib            use the controller's current TCP, no table floor\n"
                 "  --no-floor            allow jogs below the table + z margin (careful)\n"
                 "  --speed <m/s>         jog speed, at most 0.1 (default 0.03)\n"
                 "  --gripper-port <dev>  Robotiq RS-485 adapter (default as in calibrate_workspace)\n"
                 "  --gripper-hold        hold Space = closed, release = open (default: Space toggles)\n"
                 "  --no-gripper          don't connect to the gripper\n"
                 "Keys: arrows / W S move, I K J L U O rotate, 1-5 step size, Space gripper,\n"
                 "      Enter print the fingertip position, H help, Q quit\n";
}

Options parse(int argc, char** argv) {
    Options o;
    auto need = [&](int i) {
        if (i + 1 >= argc) throw std::invalid_argument(std::string("missing value for ") + argv[i]);
    };
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--ip") { need(i); o.ip = argv[++i]; }
        else if (a == "--sim") o.sim = true;
        else if (a == "--calib") { need(i); o.calib = argv[++i]; }
        else if (a == "--no-calib") o.use_calib = false;
        else if (a == "--no-floor") o.floor = false;
        else if (a == "--speed") { need(i); o.speed = std::stod(argv[++i]); }
        else if (a == "--gripper-port") { need(i); o.gripper_cfg.port = argv[++i]; o.gripper_port_given = true; }
        else if (a == "--gripper-hold") o.gripper_toggle = false;
        else if (a == "--gripper-toggle") o.gripper_toggle = true;
        else if (a == "--no-gripper") o.gripper = false;
        else if (a == "-h" || a == "--help") { usage(); std::exit(0); }
        else throw std::invalid_argument("unknown argument " + a);
    }
    if (o.sim == !o.ip.empty()) throw std::invalid_argument("give exactly one of --ip <robot-ip> or --sim");
    if (o.speed <= 0.0 || o.speed > 0.1) throw std::invalid_argument("--speed must be in (0, 0.1] m/s");
    return o;
}

std::unique_ptr<sac::GripperControl> makeGripper(const Options& o) {
    if (!o.gripper) return nullptr;
    std::unique_ptr<sac::Gripper> g;
    if (o.sim && !o.gripper_port_given) {
        g = std::make_unique<sac::SimGripper>();
    } else {
        try {
            std::cout << "   Connecting to gripper on " << o.gripper_cfg.port << "...\n";
            g = std::make_unique<sac::RobotiqSerialGripper>(o.gripper_cfg);
        } catch (const std::exception& e) {
            if (o.gripper_port_given) throw;
            ui::warn(std::string("No gripper: ") + e.what() + "  (continuing without; Space does nothing)");
            return nullptr;
        }
    }
    sac::KeyStateReader reader;
    if (!o.gripper_toggle) {
        reader = sac::makeX11SpaceReader();
        if (!reader) ui::warn("Can't read the Space key state (no X display), so Space toggles the gripper.");
    }
    auto c = std::make_unique<sac::GripperControl>(std::move(g), std::move(reader));
    ui::ok("Gripper: " + c->name() + (c->holdMode() ? "  (hold Space = closed)" : "  (Space toggles)"));
    return c;
}

std::string mm(double v) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(1) << v * 1e3;
    return s.str();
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

    std::unique_ptr<sac::RobotInterface> robot;
    std::unique_ptr<sac::GripperControl> gripper;
    int code = 0;
    try {
        std::optional<sac::CalibrationData> cal;
        if (o.use_calib) {
            if (!std::filesystem::exists(o.calib)) {
                throw std::runtime_error(o.calib + " not found (pass --calib <file> or --no-calib)");
            }
            cal = sac::loadCalibration(o.calib);
        }

        if (o.sim) {
            robot = std::make_unique<sac::SimRobot>(/*scripted=*/false);
        } else {
#ifdef SAC_HAVE_UR_RTDE
            robot = std::make_unique<sac::UrRtdeRobot>(o.ip);
#else
            throw std::runtime_error("built without ur_rtde; only --sim is available");
#endif
        }
        std::cout << '\n' << ui::bold("UR keyboard jog") << "  ·  " << robot->name() << '\n';
        if (o.sim) {
            std::cout << "   " << ui::inverse(ui::yellow(" SIMULATION ")) << ' ' << ui::yellow("No hardware moves.")
                      << '\n';
        }

        sac::JogLimits limits;
        limits.max_linear_speed = o.speed;
        if (cal) {
            sac::Pose tcp;
            tcp.position = cal->tcp_offset;
            tcp.rotation = sac::rotvecToMatrix(cal->tcp_rotvec);
            robot->setTcpOffset(tcp);
            ui::ok("TCP: calibrated fingertip from " + o.calib + " (" + mm(tcp.position.z()) + " mm from the flange)");
            if (o.floor) {
                // The floor follows the (slightly tilted) calibrated table plane.
                const sac::Plane table = cal->table;
                const double margin = cal->params.z_margin;
                limits.floor_at = [table, margin](double x, double y) { return table.heightAt(x, y) + margin; };
                ui::ok("Floor: the closed fingertips (TCP) stay " + mm(margin) +
                       " mm above the calibrated table plane (it tilts " +
                       [&] { std::ostringstream s; s << std::fixed << std::setprecision(2) << cal->table.tiltDeg(); return s.str(); }() +
                       "°)");
            }
        } else {
            ui::warn("No calibration: using the controller's TCP, no table floor.");
        }

        gripper = makeGripper(o);
        sac::printJogHelp(gripper.get());
        std::cout << "   " << ui::dim("Enter prints the fingertip position; Q quits.") << '\n';

        for (;;) {
            if (!sac::waitForRobot(*robot)) break;
            const auto r = sac::keyboardJog(*robot, limits, "Jog (Enter = print position, Q = quit)", gripper.get());
            if (r == sac::JogResult::Quit) break;
            if (r != sac::JogResult::Record) continue;
            const sac::Pose p = robot->tcpPose();
            const auto& v = p.position;
            std::ostringstream l;
            l << "fingertip  x " << std::fixed << std::setprecision(4) << v.x() << "  y " << v.y() << "  z " << v.z()
              << " m   tool yaw " << std::setprecision(1) << sac::toolYaw(p.rotation) * 180.0 / M_PI << "°";
            if (cal) {
                const double above = v.z() - cal->table.heightAt(v.x(), v.y());
                l << "   closed fingertips " << mm(above) << " mm above the table";
                if (gripper && !gripper->closed()) {
                    l << " (open: ~" << mm(above + sac::fingertipRise(sac::GripperSpec{}, 0.085)) << " mm)";
                }
            }
            ui::ok(l.str());
        }
    } catch (const std::exception& e) {
        ui::error(std::string("Error: ") + e.what());
        code = 1;
    }

    gripper.reset();
    if (robot) {
        std::cout << "   " << ui::dim("Disconnecting...") << std::flush;
        std::thread([code] {
            std::this_thread::sleep_for(std::chrono::seconds(5));
            std::cout << '\n';
            std::_Exit(code);
        }).detach();
        robot.reset();
        std::cout << ui::dim(" done") << '\n';
    }
    return code;
}
