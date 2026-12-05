#include "sac/keyboard_jog.hpp"

#include "sac/gripper.hpp"
#include "sac/term_ui.hpp"

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace sac {
namespace {

// RAII: puts the terminal in raw mode (no line buffering, no echo, Ctrl-C
// delivered as a byte) and always restores it, even on exceptions.
class RawTerminal {
public:
    RawTerminal() {
        if (!isatty(STDIN_FILENO)) throw std::runtime_error("Keyboard jogging needs an interactive terminal");
        tcgetattr(STDIN_FILENO, &saved_);
        termios raw = saved_;
        raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO | ISIG));
        raw.c_cc[VMIN] = 1;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
    ~RawTerminal() { tcsetattr(STDIN_FILENO, TCSANOW, &saved_); }
    RawTerminal(const RawTerminal&) = delete;
    RawTerminal& operator=(const RawTerminal&) = delete;

    // Drop keystrokes that piled up while the arm was moving (key auto-repeat),
    // so the robot never "catches up" on queued presses.
    static void flushPending() { tcflush(STDIN_FILENO, TCIFLUSH); }

private:
    termios saved_{};
};

enum class Key { None, Timeout, Up, Down, Left, Right, Char };

struct KeyPress {
    Key key{Key::None};
    char ch{0};
};

// Waits up to timeout_ms for a key so the status line can follow the gripper.
KeyPress readKey(int timeout_ms) {
    pollfd p{STDIN_FILENO, POLLIN, 0};
    if (poll(&p, 1, timeout_ms) <= 0) return {Key::Timeout, 0};
    char c = 0;
    if (read(STDIN_FILENO, &c, 1) != 1) return {};
    if (c != '\x1b') return {Key::Char, c};
    char seq[2] = {0, 0};
    if (read(STDIN_FILENO, &seq[0], 1) != 1 || read(STDIN_FILENO, &seq[1], 1) != 1) return {};
    if (seq[0] != '[') return {};
    switch (seq[1]) {
        case 'A': return {Key::Up, 0};
        case 'B': return {Key::Down, 0};
        case 'C': return {Key::Right, 0};
        case 'D': return {Key::Left, 0};
        default: return {};
    }
}

struct StepLevel {
    double lin_m;
    double rot_deg;
};
constexpr std::array<StepLevel, 5> kLevels{{{0.0005, 0.5}, {0.001, 1.0}, {0.005, 2.0}, {0.010, 5.0}, {0.025, 10.0}}};

std::string fmt(double v, int prec, int width = 0) {
    if (std::abs(v) < 0.5 * std::pow(10.0, -prec)) v = 0.0;  // never print "-0.0"
    std::ostringstream s;
    s << std::fixed << std::setprecision(prec) << std::setw(width) << v;
    return s.str();
}

std::string gripperLabel(const GripperControl* g) {
    if (g == nullptr) return "";
    if (g->failed()) return ui::red("ERROR");
    return g->closed() ? ui::inverse(ui::green(" CLOSED ")) : ui::yellow("  OPEN  ");
}

// One line, redrawn in place:
//   step [3] 5.0 mm / 2.0°  │  TCP  x  450.0  y   -0.0  z  300.0 mm  │  gripper  OPEN
void printStatus(RobotInterface& robot, std::size_t level, const GripperControl* gripper) {
    const Pose p = robot.tcpPose();
    std::ostringstream line;
    line << "   " << ui::dim("step") << " [" << level + 1 << "] "
         << ui::bold(fmt(kLevels[level].lin_m * 1e3, 1) + " mm / " + fmt(kLevels[level].rot_deg, 1) + "°")
         << ui::dim("  │  TCP ")
         << " x " << ui::bold(fmt(p.position.x() * 1e3, 1, 7))
         << "  y " << ui::bold(fmt(p.position.y() * 1e3, 1, 7))
         << "  z " << ui::bold(fmt(p.position.z() * 1e3, 1, 7)) << " mm";
    if (gripper != nullptr) line << ui::dim("  │  gripper ") << gripperLabel(gripper);
    std::cout << "\r\x1b[K" << line.str() << std::flush;
}

void notice(const std::string& msg) { std::cout << "\r\x1b[K" << ui::yellow("   ! " + msg) << '\n'; }

}  // namespace

bool waitForRobot(RobotInterface& robot) {
    std::string f = robot.fault();
    if (f.empty()) return true;

    std::cout << "\r\x1b[K\n   " << ui::inverse(ui::red(" ROBOT STOPPED ")) << ' ' << ui::red(ui::bold(f)) << '\n';
    ui::para("Your recorded points are safe.\n"
             "On the pendant: clear the stop (Unlock / power on + release brakes) with the area clear.\n"
             "This program then reconnects by itself.   " + ui::dim("Q = quit (progress is kept)"));

    RawTerminal term;
    std::string shown;
    auto last_try = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    for (;;) {
        f = robot.fault();
        if (f != shown) {
            std::cout << "\r\x1b[K   " << ui::dim("waiting: ") << ui::yellow(f.empty() ? "reconnecting" : f) << std::flush;
            shown = f;
        }
        // Stops and brakes are cleared by hand; anything else (script stopped,
        // connection dropped) is ours to fix, at most every second.
        const auto now = std::chrono::steady_clock::now();
        if (now - last_try > std::chrono::seconds(1)) {
            last_try = now;
            if (robot.recover()) {
                std::cout << "\r\x1b[K";
                ui::ok("Robot ready again. Carry on from where you were.");
                RawTerminal::flushPending();
                return true;
            }
        }
        const KeyPress k = readKey(200);
        if (k.key == Key::Char && (k.ch == 'q' || k.ch == 'Q' || k.ch == 3)) {
            std::cout << '\n';
            return false;
        }
    }
}

void printJogHelp(const GripperControl* gripper) {
    using ui::bold;
    using ui::dim;
    std::cout << "\n   " << bold("KEYS") << dim("  (TCP moves in the robot base frame; rotations turn about the TCP)") << '\n'
              << "     " << bold("Move   ") << "  " << bold("↑ ↓") << "  Z up / down     " << bold("← →")
              << "  Y + / -     " << bold("W S") << "  X + / -\n"
              << "     " << bold("Rotate ") << "  " << bold("I K") << "  tilt tool X     " << bold("J L")
              << "  tilt tool Y     " << bold("U O") << "  spin tool Z\n"
              << "     " << bold("Step   ") << "  " << bold("1-5") << "  0.5 · 1 · 5 · 10 · 25 mm   (0.5° · 1° · 2° · 5° · 10°)\n";
    if (gripper != nullptr) {
        std::cout << "     " << bold("Gripper") << "  " << bold("Space") << "  "
                  << (gripper->holdMode() ? "hold = closed, release = open"
                                          : "press to toggle open / closed (key hold not available)")
                  << '\n';
    }
    std::cout << "     " << bold("Points ") << "  " << bold("Enter") << " record     " << bold("X")
              << " / " << bold("Backspace") << " undo     " << bold("H") << " help     " << bold("Q")
              << " quit (progress is kept)\n\n";
}

JogResult keyboardJog(RobotInterface& robot, const JogLimits& limits, const std::string& instruction,
                      GripperControl* gripper) {
    static std::size_t level = 2;  // remembered between calls; starts at 5 mm
    std::cout << "\n   " << ui::bold(ui::cyan("▸ ")) << ui::bold(instruction) << '\n';

    RawTerminal term;
    RawTerminal::flushPending();  // a double-tapped Enter must not record a duplicate point
    printStatus(robot, level, gripper);
    bool shown_closed = gripper != nullptr && gripper->closed();

    for (;;) {
        const KeyPress k = readKey(100);
        if (gripper != nullptr) {
            if (auto err = gripper->takeError()) notice("gripper: " + *err + " (Space disabled)");
            if (gripper->closed() != shown_closed) {
                shown_closed = gripper->closed();
                printStatus(robot, level, gripper);
            }
        }
        if (!robot.fault().empty()) {
            if (!waitForRobot(robot)) return JogResult::Quit;
            printStatus(robot, level, gripper);
            continue;  // drop the key that was pressed while stopped
        }
        if (k.key == Key::Timeout) continue;

        Eigen::Vector3d dp = Eigen::Vector3d::Zero();     // base frame [m]
        Eigen::Vector3d drot = Eigen::Vector3d::Zero();   // tool frame [rad]
        const double s = kLevels[level].lin_m;
        const double r = kLevels[level].rot_deg * M_PI / 180.0;

        switch (k.key) {
            case Key::Up: dp.z() = s; break;
            case Key::Down: dp.z() = -s; break;
            case Key::Left: dp.y() = s; break;
            case Key::Right: dp.y() = -s; break;
            case Key::Char:
                switch (k.ch) {
                    case 'w': case 'W': dp.x() = s; break;
                    case 's': case 'S': dp.x() = -s; break;
                    case 'i': case 'I': drot.x() = r; break;
                    case 'k': case 'K': drot.x() = -r; break;
                    case 'j': case 'J': drot.y() = r; break;
                    case 'l': case 'L': drot.y() = -r; break;
                    case 'u': case 'U': drot.z() = r; break;
                    case 'o': case 'O': drot.z() = -r; break;
                    case ' ':
                        // Hold mode: the gripper thread reads the real key state;
                        // these bytes are just terminal auto-repeat.
                        if (gripper != nullptr && !gripper->holdMode()) gripper->toggle();
                        continue;
                    case '1': case '2': case '3': case '4': case '5':
                        level = static_cast<std::size_t>(k.ch - '1');
                        printStatus(robot, level, gripper);
                        continue;
                    case '\n': case '\r':
                        std::cout << "\r\x1b[K";
                        return JogResult::Record;
                    case 'x': case 'X': case 127: case 8:
                        std::cout << "\r\x1b[K";
                        return JogResult::Undo;
                    case 'q': case 'Q': case 3:  // 3 = Ctrl-C
                        std::cout << '\n';
                        return JogResult::Quit;
                    case 'h': case 'H':
                        std::cout << "\r\x1b[K";
                        printJogHelp(gripper);
                        printStatus(robot, level, gripper);
                        continue;
                    default: continue;
                }
                break;
            default: continue;
        }

        const Pose cur = robot.tcpPose();
        Pose target;
        target.position = cur.position + dp;
        target.rotation = cur.rotation * rotvecToMatrix(drot);  // rotate about the TCP

        std::optional<double> floor = limits.floor_z;
        if (limits.floor_at) floor = limits.floor_at(target.position.x(), target.position.y());
        // Refuse only moves that end below the floor AND go down (so you can
        // always climb out if you are already under it).
        if (floor && target.position.z() < *floor && target.position.z() < cur.position.z() - 1e-6) {
            notice("refused: would go below the table floor here (z < " + fmt(*floor * 1e3, 1) + " mm)");
            printStatus(robot, level, gripper);
            continue;
        }
        if (!robot.isWithinSafetyLimits(target)) {
            notice("refused: outside the controller's safety limits");
            printStatus(robot, level, gripper);
            continue;
        }
        // Small steps slower, so touching down is gentle. For rotation-only
        // steps the controller applies `speed` to the orientation change, so
        // use a fixed modest value (~6 deg/s).
        const bool rotation_only = dp.isZero();
        const double speed = rotation_only ? 0.1
                                           : std::min(limits.max_linear_speed, std::max(0.005, 2.0 * s));
        try {
            robot.moveLinear(target, speed, limits.accel);
        } catch (const std::exception& e) {
            // A protective stop (e.g. pressing into the table) lands here;
            // the fault check at the top of the loop handles the recovery.
            if (robot.fault().empty()) notice(std::string("move failed: ") + e.what());
        }
        RawTerminal::flushPending();
        printStatus(robot, level, gripper);
    }
}

}  // namespace sac
