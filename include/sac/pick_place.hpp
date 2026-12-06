#pragma once
// Model-based pick and place:  block A -> on top of block B -> the A+B stack
// -> into the box.
//
// The whole task is planned BEFORE the arm moves: every motion is a smooth
// rest-to-rest CartesianMotion (see trajectory.hpp) whose safe heights come
// from a geometric model of the scene (table plane from calibration.json,
// block and box sizes from the config, object positions from the input).
// Each motion is sampled at the control rate with IK solved per sample and
// checked against the calibrated workspace box, joint limits and dynamic
// limits. Nothing runs unless the full plan is valid.

#include "sac/calibration_io.hpp"
#include "sac/trajectory.hpp"
#include "sac/ur_kinematics.hpp"

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace sac {

// ---------------------------------------------------------------------------
// Configuration (config/pick_place.json). Lengths in metres, angles in degrees
// in the file, radians in code.
// ---------------------------------------------------------------------------
struct BlockSpec {
    double size_x{0.05};  // the gripper closes across this side
    double size_y{0.05};
    double size_z{0.05};  // body height = stacking pitch (studs excluded)
    double stud_height{0.0};  // studs on top (LEGO-like); they press into the block above
};

struct BoxSpec {
    double inner_x{0.20};
    double inner_y{0.15};
    double height{0.08};           // wall top above the table
    double wall_thickness{0.005};
    double floor_thickness{0.005};
    bool check_fit{true};          // false: assume the box is big enough
    double slot_pitch{0.12};       // multi-block task: blocks go into a grid of slots this far apart; 0 = all at the centre
    double drop_height{-1};        // multi-block task: open the gripper with the fingertips (TCP) this far
                                   // above the table and let the block fall; <0 = lower it onto the box floor
};

struct GripperSpec {
    double stroke{0.085};          // fully open width (Robotiq 2F-85)
    double counts_full_close{255}; // position counts at width 0 (linear map)
    double finger_pad_length{0.035};  // pad length up from the fingertips (TCP)
    double finger_width{0.022};    // pad width, perpendicular to closing
    double finger_thickness{0.010};// how far each finger sticks out past the opening
    double open_clearance{0.012};  // per side, when opening around a block
    double closing_yaw{0.0};       // closing direction in the tool xy plane, from tool x [rad]
    double grasp_width{0.0};       // grasps command this opening (0 = fully closed) and rely on the
                                   // fingers stopping on the block, so an off-centre block is still caught;
                                   // < 0: command block width - squeeze instead
    double squeeze{0.010};         // close this much past the block width (only when grasp_width < 0)
    double width_tolerance{0.010}; // allowed |measured - expected| grasp width
    bool check_grasp{true};        // false: just close and carry on (no "object caught" / width check)
    int speed{128};
    int force{100};
    double timeout_s{3.0};
    // Finger kinematics. The calibrated TCP is the fingertip with the gripper
    // FULLY CLOSED. The 2F-85 fingertips swing on a linkage arc: the wider
    // open, the higher they sit. Modelled as one link of length L that hangs
    // vertical when closed:  rise(w) = L - sqrt(L^2 - (w/2)^2),  with L set so
    // that rise(stroke) = finger_rise_open.
    double finger_rise_open{0.0197};  // fingertips this much higher fully open than closed (MEASURE)
    double min_tip_clearance{0.002};  // fingertips never closer than this to the table
    double speed_min_mps{0.020};      // Robotiq 2F-85: 20 mm/s at speed 0 ...
    double speed_max_mps{0.150};      // ... 150 mm/s at speed 255
};

// Opening commanded when grasping an object `object_width` wide.
double graspCommand(const GripperSpec& g, double object_width);

// Fingertip height above the closed-finger TCP at opening `width` [m].
double fingertipRise(const GripperSpec& g, double width);
// Seconds the fingers take to go from one opening to another.
double gripperSeconds(const GripperSpec& g, double from_width, double to_width);

struct MotionSpec {
    double rate_hz{125.0};         // control loop rate (>= 60)
    Profile profile{Profile::Septic};
    CartesianLimits cart;          // cart.horizontal_acc is ignored; see stack_horizontal_acc
    JointLimits joint;
    double stack_horizontal_acc{1.5};  // m/s^2 while carrying the loose A+B stack
    double clearance{0.03};        // above every obstacle while moving sideways
    double peak_extra{0.03};       // rise this much above the clearance height
    // Home: where each task starts and ends, the TCP (closed fingertips) at least this
    // high above the table, straight above where the arm starts. -1 = the start pose.
    double home_height{0.25};
    double drop_gap{0.002};        // release this far above the support
    double single_tip_above_bottom{-1};  // fingertip height above a block's bottom when picking it; <0 = auto
    double stack_tip_above_bottom{-1};   // ... when picking the stack; <0 = auto (pads straddle the seam)
    // calibration.json's joint envelope only spans the calibration poses, so it
    // is opt-in here. The calibrated Cartesian workspace box is always enforced.
    bool enforce_joint_envelope{false};  // stay inside the joint envelope ...
    double joint_envelope_extra{10.0 * M_PI / 180.0};  // ... widened by this much
    double elbow_limit{165.0 * M_PI / 180.0};  // |elbow| below this: upper arm / forearm self-collision
};

// Pressing block A onto B's studs (LEGO-like push fit).
struct InsertSpec {
    std::string mode{"force"};     // "force": UR force mode; "position": slow position move
    double approach_gap{0.003};    // A's bottom stops this far above B's studs before pressing
    double force{30.0};            // N, downward, to start with
    double max_force{60.0};        // N: if A stalls short of seated, the force is raised up to this ...
    double force_step{10.0};       // ... in steps of this
    double speed{0.01};            // m/s, press speed limit
    double overtravel{0.003};      // force mode may push at most this far past the seated height
    double seat_tolerance{0.0025}; // |final - seated height| must be below this
    double timeout_s{6.0};
};

struct ExecSpec {
    double servo_lookahead{0.1};   // s, ur_rtde servoJ
    double servo_gain{300};
    double max_tracking_error{0.20};  // rad, abort above this
    double settle_tolerance{0.002};   // rad, at the end of each motion
    double settle_timeout_s{2.0};
};

struct TaskConfig {
    BlockSpec block;
    BoxSpec box;
    GripperSpec gripper;
    MotionSpec motion;
    InsertSpec insert;
    ExecSpec exec;
};

TaskConfig loadTaskConfig(const std::filesystem::path& path);

// ---------------------------------------------------------------------------
// Scene input: object centres on the table (base frame) and yaw.
// ---------------------------------------------------------------------------
struct ObjectPose {
    Eigen::Vector2d xy{Eigen::Vector2d::Zero()};
    double yaw{0.0};  // rad, of the object's x side
};

struct Scene {
    ObjectPose block_a;  // picked first, stacked on B
    ObjectPose block_b;
    ObjectPose box;
};

Scene loadScene(const std::filesystem::path& path);

// Multi-block task: pick each block in turn and put it at its place, either
// on the table or in a slot of the box. Colours are labels (no vision).
struct BlockTask {
    std::string color;                 // e.g. "red"
    ObjectPose pick;
    std::optional<ObjectPose> place;   // on the table; empty = into the box
    int slot{-1};                      // box slot (0-based, row-major in the box frame); -1 = next free
};

struct MultiScene {
    ObjectPose box;
    std::vector<BlockTask> blocks;     // picked in this order
};

// True if the scene file lists "blocks" (multi-block task), false for the A/B stacking task.
bool isMultiScene(const std::filesystem::path& path);
MultiScene loadMultiScene(const std::filesystem::path& path);

// Centres (base frame) of the first `n` box slots: a centred grid of
// ceil(sqrt(n)) columns, `slot_pitch` apart, along the box's own axes.
std::vector<Eigen::Vector2d> boxSlots(const BoxSpec& box, const ObjectPose& pose, int n);

// ---------------------------------------------------------------------------
// Plan
// ---------------------------------------------------------------------------
struct GripAction {
    double width{0.0};          // commanded opening [m]
    bool expect_object{false};  // closing on an object: check it was caught
    double object_width{0.0};   // expected measured width when caught
    // Simulated finger motion (filled by the planner):
    double from_width{0.0};     // opening before
    double final_width{0.0};    // where the fingers stop (object width when catching one)
    double duration{0.0};       // s
    Pose tcp;                   // arm pose while the gripper moves (arm is still)
    double table_z{0.0};        // table under the fingers
    double tip_z_before{0.0}, tip_z_after{0.0};  // fingertip heights
};

struct PressAction {
    double force{0.0};          // N, downward, initial
    double speed{0.0};          // m/s
    double max_travel{0.0};     // m, stop after this much descent
    double seat_tolerance{0.0}; // m
    double timeout_s{0.0};
    double seat_travel{0.0};    // m, descent from the press start to seated
    double max_force{0.0};      // N, raise the force up to this while stalled short of seated
    double force_step{0.0};     // N
};

struct PlanStep {
    // Press: push straight down until seated. `traj` is the ideal (slow,
    // position-controlled) version of it, ending exactly at the seated pose.
    enum class Kind { Move, Grip, Press } kind{Kind::Move};
    std::string label;
    JointTrajectory traj;  // Move, Press
    MotionStats stats;     // Move, Press
    GripAction grip;       // Grip
    PressAction press;     // Press
    // Move / Press: gripper opening during the motion, and how far a held
    // object hangs below the TCP (0 = nothing held), for clearance reports.
    double width{0.0};
    double hang_below_tcp{0.0};
};

struct Plan {
    std::vector<PlanStep> steps;
    Pose tcp;                    // calibrated TCP (flange frame)
    Plane table;                 // calibrated table plane
    double table_z_at_box{0.0};  // for reports
    [[nodiscard]] double motionTime() const;      // arm motion only
    [[nodiscard]] double gripperTime() const;     // simulated finger motion
};

// Throws std::runtime_error with a readable reason if the task cannot be done
// safely (out of reach / workspace, box too small, etc.).
Plan planPickPlace(const TaskConfig& cfg, const CalibrationData& cal, const Scene& scene, const Joints& q_start,
                   const UrKinematics& kin = UrKinematics());

// Plans the multi-block task (no pressing): open, then for every block
// approach - grasp - carry - release, then back to the start.
Plan planMultiPickPlace(const TaskConfig& cfg, const CalibrationData& cal, const MultiScene& scene,
                        const Joints& q_start, const UrKinematics& kin = UrKinematics());

// Fingertip heights actually used (after resolving "auto").
double singleTipAboveBottom(const TaskConfig& cfg);
double stackTipAboveBottom(const TaskConfig& cfg);

}  // namespace sac
