// grid_tour: visit a list of table points with the closed fingertips just
// above the table, and wait at each one so it can be marked on the table.
//
// Used by tools/scene_gui.py ("Mark grid on table"), which writes one line to
// stdin per point: an empty line = go on to the next point, "q" = finish.
// Also usable by hand from a terminal (press Enter at each point).
//
// Every point: rise to the travel height, move over the point, come straight
// down to `hover` above the calibrated table plane, report "@AT i n x y" on
// stdout, wait. At the end it rises back to the travel height.

#include "sac/calibration_io.hpp"
#include "sac/gripper.hpp"
#include "sac/pose.hpp"
#include "sac/sim_robot.hpp"
#include "sac/term_ui.hpp"
#include "sac/trajectory.hpp"
#ifdef SAC_HAVE_UR_RTDE
#include "sac/ur_rtde_robot.hpp"
#endif

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace ui = sac::ui;

struct Options {
    std::string ip;
    bool sim{false};
    std::string calib{"calibration.json"};
    std::vector<Eigen::Vector2d> points;
    double hover{0.005};
    double travel{0.06};
    double speed{0.08};
    bool gripper{true};
    std::string gripper_port;
    bool yes{false};
};

void usage() {
    std::cout << "Usage: grid_tour (--ip <robot-ip> | --sim) --point X Y [--point X Y ...] [options]\n"
                 "  visits each point (robot base frame [m]) with the closed fingertips `hover` above the table\n"
                 "  and waits for Enter (or a line on stdin) before going on; \"q\" finishes early\n"
                 "  --calib <file>        calibration (default calibration.json)\n"
                 "  --hover <m>           fingertips above the table at each point (default 0.005, >= 0.003)\n"
                 "  --travel <m>          height above the table for moving between points (default 0.06)\n"
                 "  --speed <m/s>         linear speed, at most 0.15 (default 0.08)\n"
                 "  --gripper-port <dev>  Robotiq RS-485 adapter\n"
                 "  --no-gripper          don't close the gripper first (close it yourself)\n"
                 "  --yes                 don't ask before moving\n";
}

Options parse(int argc, char** argv) {
    Options o;
    auto need = [&](int i, int n) {
        if (i + n >= argc) throw std::invalid_argument(std::string("missing value for ") + argv[i]);
    };
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--ip") { need(i, 1); o.ip = argv[++i]; }
        else if (a == "--sim") o.sim = true;
        else if (a == "--calib") { need(i, 1); o.calib = argv[++i]; }
        else if (a == "--point") { need(i, 2); o.points.emplace_back(std::stod(argv[i + 1]), std::stod(argv[i + 2])); i += 2; }
        else if (a == "--hover") { need(i, 1); o.hover = std::stod(argv[++i]); }
        else if (a == "--travel") { need(i, 1); o.travel = std::stod(argv[++i]); }
        else if (a == "--speed") { need(i, 1); o.speed = std::stod(argv[++i]); }
        else if (a == "--gripper-port") { need(i, 1); o.gripper_port = argv[++i]; }
        else if (a == "--no-gripper") o.gripper = false;
        else if (a == "--yes") o.yes = true;
        else if (a == "-h" || a == "--help") { usage(); std::exit(0); }
        else throw std::invalid_argument("unknown argument " + a);
    }
    if (o.sim == !o.ip.empty()) throw std::invalid_argument("give exactly one of --ip <robot-ip> or --sim");
    if (o.points.empty()) throw std::invalid_argument("give at least one --point X Y");
    if (o.hover < 0.003) throw std::invalid_argument("--hover must be >= 0.003 m");
    if (o.travel < o.hover + 0.02) throw std::invalid_argument("--travel must be at least 20 mm above --hover");
    if (o.speed <= 0.0 || o.speed > 0.15) throw std::invalid_argument("--speed must be in (0, 0.15] m/s");
    return o;
}

std::string mm(double v) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(1) << v * 1e3;
    return s.str();
}

volatile std::sig_atomic_t g_stop = 0;
void onSigint(int) { g_stop = 1; }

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

    std::unique_ptr<sac::RobotInterface> robot;
    int code = 0;
    try {
        const auto cal = sac::loadCalibration(o.calib);
        const auto& w = cal.workspace;
        for (const auto& p : o.points) {
            if (p.x() < w.min.x() || p.x() > w.max.x() || p.y() < w.min.y() || p.y() > w.max.y()) {
                throw std::runtime_error("point (" + mm(p.x()) + ", " + mm(p.y()) +
                                         ") mm is outside the calibrated workspace");
            }
        }

        std::cout << '\n' << ui::bold("Grid tour") << "  ·  " << o.points.size() << " points, fingertips "
                  << mm(o.hover) << " mm above the table\n";
        if (o.sim) {
            robot = std::make_unique<sac::SimRobot>(/*scripted=*/false);
            std::cout << "   " << ui::inverse(ui::yellow(" SIMULATION ")) << ' ' << ui::yellow("No hardware moves.")
                      << '\n';
        } else {
#ifdef SAC_HAVE_UR_RTDE
            robot = std::make_unique<sac::UrRtdeRobot>(o.ip);
#else
            throw std::runtime_error("built without ur_rtde; only --sim is available");
#endif
        }
        if (const auto f = robot->fault(); !f.empty()) throw std::runtime_error("robot not ready: " + f);
        sac::Pose tcp;
        tcp.position = cal.tcp_offset;
        tcp.rotation = sac::rotvecToMatrix(cal.tcp_rotvec);
        robot->setTcpOffset(tcp);
        ui::ok("Arm: " + robot->name() + ", TCP = calibrated closed fingertip");

        if (o.gripper && !o.sim) {
            sac::RobotiqSerialConfig gc;
            if (!o.gripper_port.empty()) gc.port = o.gripper_port;
            std::cout << "   Connecting to gripper on " << gc.port << "...\n";
            sac::RobotiqSerialGripper g(gc);
            g.setClosed(true);
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));
            ui::ok("Gripper closed (the TCP is the closed fingertip)");
        }

        if (!o.sim && !o.yes) {
            ui::para(ui::yellow("The arm will move on its own. Keep the area clear and a hand on the E-stop."));
            std::cout << "   " << ui::bold("Type 'yes' to start:") << ' ' << std::flush;
            std::string line;
            if (!std::getline(std::cin, line) || line != "yes") {
                ui::warn("Not started.");
                return 1;
            }
        }

        const double yaw = sac::toolYaw(robot->tcpPose().rotation);
        const Eigen::Matrix3d R = sac::toolDown(yaw);
        auto table = [&](const Eigen::Vector2d& xy) { return cal.table.heightAt(xy.x(), xy.y()); };
        auto moveTo = [&](const Eigen::Vector2d& xy, double z, double v) {
            if (g_stop) throw std::runtime_error("stopped (Ctrl-C)");
            sac::Pose p;
            p.position = {xy.x(), xy.y(), z};
            p.rotation = R;
            if (!robot->isWithinSafetyLimits(p)) {
                throw std::runtime_error("the controller refuses the pose over (" + mm(xy.x()) + ", " + mm(xy.y()) +
                                         ") mm");
            }
            robot->moveLinear(p, v, 0.5);
            if (const auto f = robot->fault(); !f.empty()) throw std::runtime_error(f);
        };

        // Up first, where we are (never below the travel height of anything we pass).
        const auto start = robot->tcpPose().position;
        auto travelZ = [&](const Eigen::Vector2d& xy) { return std::max(table(xy) + o.travel, start.z()); };
        const Eigen::Vector2d here{start.x(), start.y()};
        double z_hi = travelZ(here);
        for (const auto& p : o.points) z_hi = std::max(z_hi, travelZ(p));
        moveTo(here, z_hi, o.speed);

        const int n = static_cast<int>(o.points.size());
        for (int i = 0; i < n; ++i) {
            const auto& p = o.points[i];
            moveTo(p, z_hi, o.speed);
            moveTo(p, table(p) + o.hover, std::min(o.speed, 0.03));
            const auto at = robot->tcpPose().position;
            std::cout << "@AT " << i + 1 << ' ' << n << ' ' << std::fixed << std::setprecision(4) << p.x() << ' '
                      << p.y() << std::endl;
            ui::ok("Point " + std::to_string(i + 1) + "/" + std::to_string(n) + " at x " + mm(at.x()) + "  y " +
                   mm(at.y()) + " mm, fingertips " + mm(at.z() - table(p)) +
                   " mm above the table. Mark it, then Enter (q = finish).");
            std::string line;
            if (!std::getline(std::cin, line) || line == "q" || g_stop) {
                moveTo(p, z_hi, std::min(o.speed, 0.03));
                if (i + 1 < n) ui::warn("Finished early.");
                break;
            }
            moveTo(p, z_hi, std::min(o.speed, 0.03));
        }
        std::cout << "@DONE" << std::endl;
        ui::ok("Tour done.");
    } catch (const std::exception& e) {
        std::cout << "@ERROR " << e.what() << std::endl;
        ui::error(std::string("Error: ") + e.what());
        code = 1;
    }

    if (robot) {
        std::thread([code] {
            std::this_thread::sleep_for(std::chrono::seconds(5));
            std::_Exit(code);
        }).detach();
        robot.reset();
    }
    return code;
}
