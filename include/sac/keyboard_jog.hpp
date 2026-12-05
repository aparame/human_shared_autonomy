#pragma once
// Keyboard jogging in discrete steps. Each keypress = one short blocking moveL
// of a fixed size, so a held/stuck key can never leave the arm moving, and you
// can creep onto a surface 0.5 mm at a time.
//
//   Up / Down arrows   : TCP  +Z / -Z  (base frame)
//   Left / Right arrows: TCP  +Y / -Y  (base frame)
//   W / S              : TCP  +X / -X  (base frame)
//   I / K              : tilt about TOOL x  (+/-)
//   J / L              : tilt about TOOL y  (+/-)
//   U / O              : spin about TOOL z  (+/-)
//   1..5               : step size  0.5 mm/0.5deg ... 25 mm/10deg
//   Space              : gripper - hold = closed, release = open
//                        (toggle instead when the key state can't be read)
//   Enter              : record this point
//   X  or Backspace    : undo last recorded point
//   Q  or Ctrl-C       : stop (recorded points stay in the progress file)
//   H                  : help
//
// Rotations turn about the CURRENT TCP, so the fingertip stays (nearly) put.
// A protective stop no longer ends the run: the jog loop waits until it is
// cleared on the pendant, reconnects, and carries on.

#include "sac/robot_interface.hpp"

#include <functional>
#include <optional>
#include <string>

namespace sac {

class GripperControl;

enum class JogResult { Record, Undo, Quit };

struct JogLimits {
    std::optional<double> floor_z;    // refuse jogs whose target is below this TCP z
    // Floor that varies over the table (e.g. the tilted table plane + margin);
    // used instead of floor_z when set.
    std::function<double(double x, double y)> floor_at;
    double max_linear_speed{0.03};    // m/s
    double accel{0.3};                // m/s^2
};

// Runs the jog loop until the operator records, undoes or quits.
// `gripper` may be null (no gripper connected).
JogResult keyboardJog(RobotInterface& robot, const JogLimits& limits, const std::string& instruction,
                      GripperControl* gripper = nullptr);

void printJogHelp(const GripperControl* gripper = nullptr);

// If the robot reports a fault (protective stop, e-stop, script stopped),
// tells the operator what to clear on the pendant and waits, retrying
// robot.recover() until the arm can be commanded again. Recorded points are
// untouched. Returns true when ready (at once if there was no fault), false if
// the operator pressed Q while waiting. Needs an interactive terminal.
bool waitForRobot(RobotInterface& robot);

}  // namespace sac
