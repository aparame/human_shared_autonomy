#include "sac/pick_place.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace sac {
namespace {

using nlohmann::json;
constexpr double kDeg = M_PI / 180.0;

json readJson(const std::filesystem::path& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("Cannot read " + path.string());
    return json::parse(f, nullptr, true, /*ignore_comments=*/true);
}

template <typename T>
void get(const json& j, const char* key, T& out) {
    if (j.contains(key)) out = j.at(key).get<T>();
}

void getLimits(const json& j, const char* key, Limits3& l) {
    if (!j.contains(key)) return;
    const auto& o = j.at(key);
    get(o, "v", l.v);
    get(o, "a", l.a);
    get(o, "j", l.j);
}

std::string mm(double v) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(1) << v * 1e3 << " mm";
    return s.str();
}

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

}  // namespace

// ---------------------------------------------------------------------------
// Loading
// ---------------------------------------------------------------------------
TaskConfig loadTaskConfig(const std::filesystem::path& path) {
    const json j = readJson(path);
    TaskConfig c;
    if (j.contains("block")) {
        const auto& b = j["block"];
        get(b, "size_x", c.block.size_x);
        get(b, "size_y", c.block.size_y);
        get(b, "size_z", c.block.size_z);
        get(b, "stud_height", c.block.stud_height);
    }
    if (j.contains("box")) {
        const auto& b = j["box"];
        get(b, "inner_x", c.box.inner_x);
        get(b, "inner_y", c.box.inner_y);
        get(b, "height", c.box.height);
        get(b, "wall_thickness", c.box.wall_thickness);
        get(b, "floor_thickness", c.box.floor_thickness);
        get(b, "check_fit", c.box.check_fit);
        get(b, "slot_pitch", c.box.slot_pitch);
        get(b, "drop_height", c.box.drop_height);
        if (c.box.slot_pitch < 0) throw std::runtime_error("box.slot_pitch must be >= 0");
    }
    if (j.contains("gripper")) {
        const auto& g = j["gripper"];
        get(g, "stroke", c.gripper.stroke);
        get(g, "counts_full_close", c.gripper.counts_full_close);
        get(g, "finger_pad_length", c.gripper.finger_pad_length);
        get(g, "finger_width", c.gripper.finger_width);
        get(g, "finger_thickness", c.gripper.finger_thickness);
        get(g, "open_clearance", c.gripper.open_clearance);
        if (g.contains("closing_yaw_deg")) c.gripper.closing_yaw = g["closing_yaw_deg"].get<double>() * kDeg;
        get(g, "squeeze", c.gripper.squeeze);
        get(g, "grasp_width", c.gripper.grasp_width);
        get(g, "check_grasp", c.gripper.check_grasp);
        get(g, "width_tolerance", c.gripper.width_tolerance);
        get(g, "speed", c.gripper.speed);
        get(g, "force", c.gripper.force);
        get(g, "timeout_s", c.gripper.timeout_s);
        get(g, "finger_rise_open", c.gripper.finger_rise_open);
        get(g, "min_tip_clearance", c.gripper.min_tip_clearance);
        get(g, "speed_min_mps", c.gripper.speed_min_mps);
        get(g, "speed_max_mps", c.gripper.speed_max_mps);
        if (c.gripper.finger_rise_open <= 0 || c.gripper.finger_rise_open >= c.gripper.stroke) {
            throw std::runtime_error("gripper.finger_rise_open must be in (0, stroke)");
        }
    }
    if (j.contains("motion")) {
        const auto& m = j["motion"];
        get(m, "rate_hz", c.motion.rate_hz);
        if (m.contains("profile")) {
            const auto p = m["profile"].get<std::string>();
            if (p == "septic") c.motion.profile = Profile::Septic;
            else if (p == "quintic") c.motion.profile = Profile::Quintic;
            else throw std::runtime_error("motion.profile must be 'septic' or 'quintic'");
        }
        getLimits(m, "linear", c.motion.cart.linear);
        getLimits(m, "angular", c.motion.cart.angular);
        if (m.contains("joint")) {
            get(m["joint"], "v", c.motion.joint.v);
            get(m["joint"], "a", c.motion.joint.a);
            get(m["joint"], "j", c.motion.joint.j);
        }
        get(m, "stack_horizontal_acc", c.motion.stack_horizontal_acc);
        get(m, "clearance", c.motion.clearance);
        get(m, "peak_extra", c.motion.peak_extra);
        get(m, "home_height", c.motion.home_height);
        get(m, "drop_gap", c.motion.drop_gap);
        get(m, "single_tip_above_bottom", c.motion.single_tip_above_bottom);
        get(m, "stack_tip_above_bottom", c.motion.stack_tip_above_bottom);
        get(m, "enforce_joint_envelope", c.motion.enforce_joint_envelope);
        if (m.contains("elbow_limit_deg")) c.motion.elbow_limit = m["elbow_limit_deg"].get<double>() * kDeg;
        if (m.contains("joint_envelope_extra_deg")) c.motion.joint_envelope_extra = m["joint_envelope_extra_deg"].get<double>() * kDeg;
    }
    if (j.contains("insert")) {
        const auto& n = j["insert"];
        get(n, "mode", c.insert.mode);
        get(n, "approach_gap", c.insert.approach_gap);
        get(n, "force", c.insert.force);
        get(n, "max_force", c.insert.max_force);
        get(n, "force_step", c.insert.force_step);
        get(n, "speed", c.insert.speed);
        get(n, "overtravel", c.insert.overtravel);
        get(n, "seat_tolerance", c.insert.seat_tolerance);
        get(n, "timeout_s", c.insert.timeout_s);
        if (c.insert.mode != "force" && c.insert.mode != "position") {
            throw std::runtime_error("insert.mode must be 'force' or 'position'");
        }
        if (c.insert.force <= 0 || c.insert.force > 80) throw std::runtime_error("insert.force must be in (0, 80] N");
        if (c.insert.max_force < c.insert.force || c.insert.max_force > 80) {
            throw std::runtime_error("insert.max_force must be in [force, 80] N");
        }
        if (c.insert.force_step < 0) throw std::runtime_error("insert.force_step must be >= 0");
    }
    if (j.contains("exec")) {
        const auto& e = j["exec"];
        get(e, "servo_lookahead", c.exec.servo_lookahead);
        get(e, "servo_gain", c.exec.servo_gain);
        get(e, "max_tracking_error", c.exec.max_tracking_error);
        get(e, "settle_tolerance", c.exec.settle_tolerance);
        get(e, "settle_timeout_s", c.exec.settle_timeout_s);
    }
    if (c.motion.rate_hz < 60.0) throw std::runtime_error("motion.rate_hz must be >= 60");
    if (c.motion.cart.linear.a >= 0.5 * 9.81) {
        throw std::runtime_error("motion.linear.a must be < 4.9 m/s^2 so a loose top block never lifts off");
    }
    return c;
}

Scene loadScene(const std::filesystem::path& path) {
    const json j = readJson(path);
    auto obj = [&](const char* key) {
        if (!j.contains(key)) throw std::runtime_error(path.string() + ": missing \"" + key + "\"");
        const auto& o = j[key];
        ObjectPose p;
        p.xy = {o.at("x").get<double>(), o.at("y").get<double>()};
        p.yaw = o.value("yaw_deg", 0.0) * kDeg;
        return p;
    };
    return {obj("block_a"), obj("block_b"), obj("box")};
}

namespace {
ObjectPose poseOf(const json& o) {
    ObjectPose p;
    p.xy = {o.at("x").get<double>(), o.at("y").get<double>()};
    p.yaw = o.value("yaw_deg", 0.0) * kDeg;
    return p;
}
}  // namespace

bool isMultiScene(const std::filesystem::path& path) { return readJson(path).contains("blocks"); }

MultiScene loadMultiScene(const std::filesystem::path& path) {
    const json j = readJson(path);
    if (!j.contains("box")) throw std::runtime_error(path.string() + ": missing \"box\"");
    if (!j.contains("blocks") || !j["blocks"].is_array() || j["blocks"].empty()) {
        throw std::runtime_error(path.string() + ": \"blocks\" must be a non-empty list");
    }
    MultiScene s;
    s.box = poseOf(j["box"]);
    int k = 0;
    for (const auto& b : j["blocks"]) {
        BlockTask t;
        t.color = b.value("color", "block " + std::to_string(++k));
        t.pick = poseOf(b);
        if (b.contains("place")) {
            const auto& pl = b["place"];
            if (pl.is_string()) {
                if (pl.get<std::string>() != "box") throw std::runtime_error(t.color + ": place must be \"box\" or {x, y}");
            } else if (pl.contains("slot")) {
                t.slot = pl["slot"].get<int>();
            } else {
                t.place = poseOf(pl);
            }
        }
        s.blocks.push_back(std::move(t));
    }
    return s;
}

std::vector<Eigen::Vector2d> boxSlots(const BoxSpec& box, const ObjectPose& pose, int n) {
    const int cols = std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(n)))));
    const int rows = (n + cols - 1) / cols;
    const Eigen::Rotation2Dd R(pose.yaw);
    std::vector<Eigen::Vector2d> out;
    for (int i = 0; i < n; ++i) {
        const int r = i / cols, c = i % cols;
        const Eigen::Vector2d local{(c - 0.5 * (cols - 1)) * box.slot_pitch, (r - 0.5 * (rows - 1)) * box.slot_pitch};
        out.push_back(pose.xy + R * local);
    }
    return out;
}

// ---------------------------------------------------------------------------
// Planning
// ---------------------------------------------------------------------------
double singleTipAboveBottom(const TaskConfig& c) {
    if (c.motion.single_tip_above_bottom >= 0) return c.motion.single_tip_above_bottom;
    // Pads cover as much of the block as possible without the tips nearing the table.
    return std::max(0.005, c.block.size_z - c.gripper.finger_pad_length);
}

double stackTipAboveBottom(const TaskConfig& c) {
    if (c.motion.stack_tip_above_bottom >= 0) return c.motion.stack_tip_above_bottom;
    // Pads straddle the seam between the blocks, holding both.
    return std::max(0.005, c.block.size_z - 0.5 * c.gripper.finger_pad_length);
}

double graspCommand(const GripperSpec& g, double object_width) {
    if (g.grasp_width >= 0) return std::min(g.grasp_width, object_width);
    return std::max(0.0, object_width - g.squeeze);
}

double fingertipRise(const GripperSpec& g, double width) {
    const double h = 0.5 * g.stroke, R = g.finger_rise_open;
    const double L = (h * h + R * R) / (2 * R);
    const double x = std::clamp(0.5 * width, 0.0, h);
    return L - std::sqrt(L * L - x * x);
}

double gripperSeconds(const GripperSpec& g, double from_width, double to_width) {
    const double v = g.speed_min_mps + (g.speed_max_mps - g.speed_min_mps) * std::clamp(g.speed, 0, 255) / 255.0;
    return std::abs(to_width - from_width) / v;
}

double Plan::gripperTime() const {
    double t = 0.0;
    for (const auto& s : steps) t += s.kind == PlanStep::Kind::Grip ? s.grip.duration : 0.0;
    return t;
}

double Plan::motionTime() const {
    double t = 0.0;
    for (const auto& s : steps) t += s.kind != PlanStep::Kind::Grip ? s.traj.duration() : 0.0;
    return t;
}

namespace {

class Planner {
public:
    Planner(const TaskConfig& cfg, const CalibrationData& cal, const UrKinematics& kin, const Joints& q_start)
        : cfg_(cfg), cal_(cal), kin_(kin), q_(q_start) {
        tcp_.position = cal.tcp_offset;
        tcp_.rotation = rotvecToMatrix(cal.tcp_rotvec);
        start_pose_ = kin_.flange(q_start) * tcp_;
        // Hard joint range: UR +-2*pi, elbow folded no further than elbow_limit.
        env_min_ = {-2 * M_PI, -2 * M_PI, -cfg.motion.elbow_limit, -2 * M_PI, -2 * M_PI, -2 * M_PI};
        env_max_ = {2 * M_PI, 2 * M_PI, cfg.motion.elbow_limit, 2 * M_PI, 2 * M_PI, 2 * M_PI};
        // Optional: the calibrated envelope, widened to include where the arm starts.
        if (cfg.motion.enforce_joint_envelope && cal.joint_envelope.min.size() == 6) {
            env_min_ = cal.joint_envelope.min;
            env_max_ = cal.joint_envelope.max;
            for (int j = 0; j < 6; ++j) {
                env_min_[j] = std::min(env_min_[j] - cfg.motion.joint_envelope_extra, q_start[j] - 0.02);
                env_max_[j] = std::max(env_max_[j] + cfg.motion.joint_envelope_extra, q_start[j] + 0.02);
            }
        }
    }

    const Pose& startPose() const { return start_pose_; }

    // Home = the start pose, raised to motion.home_height above the table if it is lower.
    Pose homePose() const {
        Pose h = start_pose_;
        const double hh = cfg_.motion.home_height;
        if (hh >= 0) h.position.z() = std::max(h.position.z(), tableZ(h.position.head<2>()) + hh);
        return h;
    }
    // First step of a task: rise straight up to home if the arm starts lower.
    void riseToHome(Plan& plan) {
        const Pose h = homePose();
        if (h.position.z() - start_pose_.position.z() < 1e-3) return;
        if (h.position.z() > cal_.workspace.max.z() + 1e-6) {
            throw std::runtime_error("home (" + mm(cfg_.motion.home_height) +
                                     " above the table) is above the calibrated ceiling; lower motion.home_height");
        }
        move(plan, "Rise to home", {h}, h.position.z(), 1e9, false, true);
    }
    const Pose& tcp() const { return tcp_; }
    double tableZ(const Eigen::Vector2d& xy) const { return cal_.table.heightAt(xy.x(), xy.y()); }

    // Gripper action with the arm still. Simulates the fingers' arc and
    // refuses it if the fingertips would come too close to the table.
    void grip(Plan& plan, const std::string& label, double width, bool expect = false, double obj_width = 0.0) {
        const auto& G = cfg_.gripper;
        PlanStep s;
        s.kind = PlanStep::Kind::Grip;
        s.label = label;
        auto& g = s.grip;
        g.width = width;
        g.expect_object = expect;
        g.object_width = obj_width;
        g.from_width = width_;
        g.final_width = expect ? std::max(width, obj_width) : width;
        g.duration = gripperSeconds(G, g.from_width, g.final_width);
        g.tcp = kin_.flange(q_) * tcp_;
        g.table_z = tableZ(g.tcp.position.head<2>());
        g.tip_z_before = g.tcp.position.z() + fingertipRise(G, g.from_width);
        g.tip_z_after = g.tcp.position.z() + fingertipRise(G, g.final_width);
        // rise() is monotonic in the opening, so the lowest point is at an end.
        // If nothing is caught the fingers go all the way to the commanded width.
        const double tip_miss = g.tcp.position.z() + fingertipRise(G, width);
        const double low = std::min({g.tip_z_before, g.tip_z_after, tip_miss}) - g.table_z;
        if (low < G.min_tip_clearance) {
            throw std::runtime_error("\"" + label + "\": the fingertips would come within " + mm(low) +
                                     " of the table (minimum " + mm(G.min_tip_clearance) + ")");
        }
        width_ = g.final_width;
        plan.steps.push_back(std::move(s));
    }

    void setHang(double hang) { hang_ = hang; }

    // Plans a rest-to-rest motion to the first reachable target among
    // `targets` (alternative tool yaws), appends it, and returns the index used.
    std::size_t move(Plan& plan, const std::string& label, const std::vector<Pose>& targets, double z_clear,
                     double horizontal_acc, bool check_workspace, bool vertical_only = false,
                     const Limits3* linear_override = nullptr) {
        const Pose start = kin_.flange(q_) * tcp_;
        const double ceiling = cal_.workspace.max.z();
        std::string errors;
        for (std::size_t i = 0; i < targets.size(); ++i) {
            try {
                double zc0 = z_clear, zc1 = z_clear, zpk = z_clear + cfg_.motion.peak_extra;
                if (vertical_only) {
                    zc0 = zc1 = zpk = std::max(start.position.z(), targets[i].position.z());
                } else {
                    if (z_clear > ceiling + 1e-6) {
                        throw std::runtime_error("needs to rise to " + mm(z_clear) +
                                                 ", above the calibrated ceiling " + mm(ceiling));
                    }
                    zpk = std::max(z_clear, std::min(zpk, ceiling));
                }
                SampleOptions opt;
                opt.dt = 1.0 / cfg_.motion.rate_hz;
                opt.cart = cfg_.motion.cart;
                opt.cart.horizontal_acc = horizontal_acc;
                if (linear_override) opt.cart.linear = *linear_override;
                opt.joint = cfg_.motion.joint;
                opt.joint_min = env_min_;
                opt.joint_max = env_max_;
                CartesianMotion m(start, targets[i], zc0, zc1, zpk, opt.cart, cfg_.motion.profile);
                PlanStep s;
                s.kind = PlanStep::Kind::Move;
                s.label = label;
                s.traj = sampleMotion(m, kin_, tcp_, q_, opt, &s.stats);
                if (check_workspace) checkWorkspace(s.traj);
                checkFingertips(s.traj);
                s.width = width_;
                s.hang_below_tcp = hang_;
                q_ = s.traj.q.back();
                plan.steps.push_back(std::move(s));
                return i;
            } catch (const std::exception& e) {
                errors += "\n  - option " + std::to_string(i + 1) + ": " + e.what();
            }
        }
        throw std::runtime_error("Cannot plan \"" + label + "\":" + errors);
    }

    // Tool yaws that put the closing direction along `axis_yaw` (mod pi),
    // optionally also along axis_yaw + 90 deg, nearest the current yaw first.
    std::vector<double> yaws(double axis_yaw, bool square) const {
        const double cur = toolYaw((kin_.flange(q_) * tcp_).rotation);
        std::vector<double> out;
        const int n = square ? 4 : 2;
        for (int i = 0; i < n; ++i) out.push_back(wrap(axis_yaw + cfg_.gripper.closing_yaw + i * M_PI / (n / 2)));
        std::sort(out.begin(), out.end(),
                  [&](double a, double b) { return std::abs(wrap(a - cur)) < std::abs(wrap(b - cur)); });
        return out;
    }

    Pose down(const Eigen::Vector2d& xy, double z, double yaw) const {
        Pose p;
        p.position = {xy.x(), xy.y(), z};
        p.rotation = toolDown(yaw);
        return p;
    }

private:
    // The real fingertips (TCP + rise at the current opening) stay above the table.
    void checkFingertips(const JointTrajectory& t) const {
        const double rise = fingertipRise(cfg_.gripper, width_);
        for (const auto& p : t.tcp) {
            const auto& v = p.position;
            const double gap = v.z() + rise - tableZ(v.head<2>());
            if (gap < cfg_.gripper.min_tip_clearance - 1e-9) {
                throw std::runtime_error("fingertips come within " + mm(gap) + " of the table at (" + mm(v.x()) +
                                         ", " + mm(v.y()) + ")");
            }
        }
    }

    void checkWorkspace(const JointTrajectory& t) const {
        const auto& w = cal_.workspace;
        constexpr double tol = 0.002;
        for (const auto& p : t.tcp) {
            const auto& v = p.position;
            // Floor: the local table height + margin (the box's flat min z is the
            // HIGHEST table point + margin, too strict where the table is lower).
            const double floor = cal_.table.heightAt(v.x(), v.y()) + cal_.params.z_margin;
            const double tip = v.z() + fingertipRise(cfg_.gripper, width_);  // real fingertips
            if (v.x() < w.min.x() - tol || v.x() > w.max.x() + tol || v.y() < w.min.y() - tol ||
                v.y() > w.max.y() + tol || tip < floor - tol || v.z() > w.max.z() + tol) {
                throw std::runtime_error("TCP leaves the calibrated workspace at (" + mm(v.x()) + ", " + mm(v.y()) +
                                         ", " + mm(v.z()) + ")");
            }
        }
    }

    const TaskConfig& cfg_;
    const CalibrationData& cal_;
    const UrKinematics& kin_;
    Joints q_;
    Pose tcp_, start_pose_;
    std::vector<double> env_min_, env_max_;
    double width_{0.0};  // current opening; unknown at the start, so assume closed (lowest fingertips)
    double hang_{0.0};
};

}  // namespace

Plan planPickPlace(const TaskConfig& cfg, const CalibrationData& cal, const Scene& scene, const Joints& q_start,
                   const UrKinematics& kin) {
    const auto& B = cfg.block;
    const auto& X = cfg.box;
    const auto& G = cfg.gripper;
    const auto& M = cfg.motion;

    // --- Static checks ---------------------------------------------------------
    const double w_open = B.size_x + 2 * G.open_clearance;
    if (w_open > G.stroke) {
        throw std::runtime_error("block (" + mm(B.size_x) + ") + 2 x open_clearance is wider than the gripper stroke");
    }
    const double tip1 = singleTipAboveBottom(cfg);
    const double tip2 = stackTipAboveBottom(cfg);
    if (tip1 >= B.size_z) throw std::runtime_error("single_tip_above_bottom must be below the block top");
    if (tip2 >= 2 * B.size_z) throw std::runtime_error("stack_tip_above_bottom must be below the stack top");
    for (const auto& [name, o] : {std::pair{"block A", scene.block_a}, {"block B", scene.block_b}, {"box", scene.box}}) {
        const auto& w = cal.workspace;
        if (o.xy.x() < w.min.x() || o.xy.x() > w.max.x() || o.xy.y() < w.min.y() || o.xy.y() > w.max.y()) {
            throw std::runtime_error(std::string(name) + " at (" + mm(o.xy.x()) + ", " + mm(o.xy.y()) +
                                     ") is outside the calibrated workspace");
        }
    }
    const double ab = (scene.block_a.xy - scene.block_b.xy).norm();
    if (ab < std::hypot(B.size_x, B.size_y)) throw std::runtime_error("blocks A and B overlap");

    const bool square = std::abs(B.size_x - B.size_y) < 1e-3;
    Planner p(cfg, cal, kin, q_start);
    Plan plan;
    plan.tcp = p.tcp();
    plan.table = cal.table;
    // tip1 / tip2 are REAL fingertip heights above the object's bottom while
    // gripping it. The TCP (closed fingertip) is lower than that by the finger
    // rise at the block's width.
    const double riseB = fingertipRise(G, B.size_x);
    const double off1 = tip1 - riseB, off2 = tip2 - riseB;  // TCP above the held object's bottom

    const double tA = p.tableZ(scene.block_a.xy), tB = p.tableZ(scene.block_b.xy), tBox = p.tableZ(scene.box.xy);
    plan.table_z_at_box = tBox;
    const double h = B.size_z, stud = B.stud_height, c = M.clearance;
    const double box_top = tBox + X.height;
    // Everything sideways moves must clear (lowest point of what hangs below
    // the fingertips) + clearance above (every obstacle still on the table).
    auto clear = [&](std::initializer_list<double> tops, double below_tip) {
        return std::max(tops) + c + below_tip;
    };

    // 1. open around block A, go to it
    p.riseToHome(plan);
    p.grip(plan, "Open gripper", w_open);
    {
        std::vector<Pose> t;
        for (double y : p.yaws(scene.block_a.yaw, square)) t.push_back(p.down(scene.block_a.xy, tA + off1, y));
        p.move(plan, "Approach block A", t, clear({tA + h + stud, tB + h + stud, box_top}, 0.0), 1e9, false);
    }
    p.grip(plan, "Grasp block A", graspCommand(G, B.size_x), true, B.size_x);
    p.setHang(off1);

    // 2. carry A onto B, aligned with B. With studs: stop just above them,
    //    then press A down until it seats (A's bottom on B's top).
    const double seated_tip = tB + h + off1;
    const double pre_tip = seated_tip + (stud > 0 ? stud + cfg.insert.approach_gap : M.drop_gap);
    {
        std::vector<Pose> t;
        for (double y : p.yaws(scene.block_b.yaw, square)) t.push_back(p.down(scene.block_b.xy, pre_tip, y));
        p.move(plan, "Carry A onto B", t, clear({tB + h + stud, box_top}, off1), 1e9, true);
    }
    if (stud > 0) {
        const auto& I = cfg.insert;
        Pose seat = plan.steps.back().traj.tcp.back();
        seat.position.z() = seated_tip;
        const Limits3 slow{I.speed, 0.2, 2.0};
        p.move(plan, "Press A onto B", {seat}, 0.0, 1e9, true, /*vertical_only=*/true, &slow);
        auto& st = plan.steps.back();
        st.kind = PlanStep::Kind::Press;
        st.press = {I.force,          I.speed,           pre_tip - seated_tip + I.overtravel, I.seat_tolerance,
                    I.timeout_s,      pre_tip - seated_tip, I.max_force,                       I.force_step};
    }
    p.grip(plan, "Release A on B", w_open);
    p.setHang(0.0);

    // 3. slide the open fingers straight down around the stack, grasp both
    const Pose at_place = plan.steps[plan.steps.size() - 2].traj.tcp.back();  // end of "Carry A onto B"
    {
        Pose t = at_place;
        t.position.z() = tB + off2;
        p.move(plan, "Lower around the stack", {t}, 0.0, 1e9, true, /*vertical_only=*/true);
    }
    p.grip(plan, "Grasp the A+B stack", graspCommand(G, B.size_x), true, B.size_x);
    p.setHang(off2);

    // 4. carry the stack into the box (gentle sideways acceleration: A sits loose on B)
    {
        const double margin = 0.005;
        const double half[2] = {0.5 * X.inner_x - margin, 0.5 * X.inner_y - margin};
        const double along = std::max(0.5 * w_open + G.finger_thickness, 0.5 * B.size_x);
        const double across = std::max(0.5 * B.size_y, 0.5 * G.finger_width);
        std::vector<Pose> t;
        const double cur_yaw = toolYaw(at_place.rotation);
        std::vector<double> ys;
        for (int axis = 0; axis < 2; ++axis) {  // close along the box's x (0) or y (1) side
            if (along > half[axis] || across > half[1 - axis]) continue;
            for (int flip = 0; flip < 2; ++flip) {
                ys.push_back(wrap(scene.box.yaw + axis * M_PI / 2 + G.closing_yaw + flip * M_PI));
            }
        }
        if (!X.check_fit) {  // box assumed big enough: any closing direction
            ys.clear();
            for (int i = 0; i < 4; ++i) ys.push_back(wrap(scene.box.yaw + G.closing_yaw + i * M_PI / 2));
        }
        if (ys.empty()) {
            throw std::runtime_error("the stack plus open fingers (" + mm(2 * along) + " x " + mm(2 * across) +
                                     ") does not fit inside the box (" + mm(X.inner_x) + " x " + mm(X.inner_y) +
                                     " minus 5 mm margins)");
        }
        std::sort(ys.begin(), ys.end(),
                  [&](double a, double b) { return std::abs(wrap(a - cur_yaw)) < std::abs(wrap(b - cur_yaw)); });
        const double drop_tip = tBox + X.floor_thickness + M.drop_gap + off2;
        for (double y : ys) t.push_back(p.down(scene.box.xy, drop_tip, y));
        p.move(plan, "Carry the stack into the box", t, clear({box_top}, off2), M.stack_horizontal_acc, true);
    }
    p.grip(plan, "Release the stack", w_open);
    p.setHang(0.0);

    // 5. back home
    p.move(plan, "Retreat to home", {p.homePose()},
           clear({box_top, tBox + X.floor_thickness + 2 * h + stud}, 0.0), 1e9, false);
    return plan;
}

Plan planMultiPickPlace(const TaskConfig& cfg, const CalibrationData& cal, const MultiScene& scene,
                        const Joints& q_start, const UrKinematics& kin) {
    const auto& B = cfg.block;
    const auto& X = cfg.box;
    const auto& G = cfg.gripper;
    const auto& M = cfg.motion;
    const int n = static_cast<int>(scene.blocks.size());
    if (n == 0) throw std::runtime_error("no blocks to move");

    // --- Static checks ---------------------------------------------------------
    const double w_open = B.size_x + 2 * G.open_clearance;
    if (w_open > G.stroke) {
        throw std::runtime_error("block (" + mm(B.size_x) + ") + 2 x open_clearance is wider than the gripper stroke");
    }
    const double tip1 = singleTipAboveBottom(cfg);
    if (tip1 >= B.size_z) throw std::runtime_error("single_tip_above_bottom must be below the block top");

    // Resolve box slots: explicit ones first, the rest take the next free slot.
    int n_box = 0, max_slot = -1;
    for (const auto& b : scene.blocks) {
        if (!b.place) ++n_box;
        max_slot = std::max(max_slot, b.slot);
    }
    const auto slots = boxSlots(X, scene.box, std::max(n_box, max_slot + 1));
    std::vector<bool> used(slots.size(), false);
    for (const auto& b : scene.blocks) {
        if (b.place || b.slot < 0 || X.slot_pitch == 0) continue;  // pitch 0: one shared drop spot
        if (used[b.slot]) throw std::runtime_error("box slot " + std::to_string(b.slot + 1) + " is used twice");
        used[b.slot] = true;
    }
    std::vector<ObjectPose> dest(n);
    std::vector<int> slot_of(n, -1);
    for (int i = 0, next = 0; i < n; ++i) {
        const auto& b = scene.blocks[i];
        if (b.place) {
            dest[i] = *b.place;
            continue;
        }
        int s = b.slot;
        if (s < 0 && X.slot_pitch == 0) {
            s = 0;
        } else if (s < 0) {
            while (used[next]) ++next;
            s = next;
            used[s] = true;
        }
        slot_of[i] = s;
        dest[i] = {slots[s], scene.box.yaw};
    }

    // Open fingers around a block: half-extent along the closing direction.
    const double along = 0.5 * w_open + G.finger_thickness;
    const double half_diag = 0.5 * std::hypot(B.size_x, B.size_y);
    const auto& w = cal.workspace;
    auto inWorkspace = [&](const std::string& what, const Eigen::Vector2d& xy) {
        if (xy.x() < w.min.x() || xy.x() > w.max.x() || xy.y() < w.min.y() || xy.y() > w.max.y()) {
            throw std::runtime_error(what + " at (" + mm(xy.x()) + ", " + mm(xy.y()) +
                                     ") is outside the calibrated workspace");
        }
    };
    inWorkspace("the box", scene.box.xy);
    // Box footprint (outer), for keeping table spots clear of the walls.
    const Eigen::Rotation2Dd Rbox(scene.box.yaw);
    const double ox = 0.5 * X.inner_x + X.wall_thickness, oy = 0.5 * X.inner_y + X.wall_thickness;
    auto distToBox = [&](const Eigen::Vector2d& xy) {
        const Eigen::Vector2d l = Rbox.inverse() * (xy - scene.box.xy);
        const double dx = std::max(std::abs(l.x()) - ox, 0.0), dy = std::max(std::abs(l.y()) - oy, 0.0);
        return std::hypot(dx, dy);
    };
    struct Spot {
        std::string what;
        Eigen::Vector2d xy;
        int block;
        double yaw;
    };
    std::vector<Spot> spots;  // everything that stands on the table at some time
    for (int i = 0; i < n; ++i) {
        const auto& b = scene.blocks[i];
        inWorkspace(b.color + " block", b.pick.xy);
        spots.push_back({b.color + " block", b.pick.xy, i, b.pick.yaw});
        if (b.place) {
            inWorkspace(b.color + " block's place", b.place->xy);
            spots.push_back({b.color + " block's place", b.place->xy, i, b.place->yaw});
        } else {
            inWorkspace(b.color + " block's box slot", dest[i].xy);
        }
    }
    const double min_gap = along + half_diag + 0.005;  // open fingers beside a neighbour
    // Box wall vs the open fingers around a block. When block and box are square
    // to each other this uses the real outline (fingers along the closing
    // direction, the block's length across it); otherwise the circle around it.
    constexpr double kBoxMargin = 0.005;
    const double across = std::max(0.5 * B.size_y, 0.5 * G.finger_width);
    auto fingersToBox = [&](const Eigen::Vector2d& xy, double yaw) {
        const double rel = std::remainder(yaw - scene.box.yaw, M_PI / 2);
        if (std::abs(rel) > 1e-3) return distToBox(xy) - (along + half_diag);
        const double q = std::remainder(yaw - scene.box.yaw, M_PI);  // 0: fingers open along box x
        const bool swap = std::abs(q) > 0.25 * M_PI;
        const double fx = swap ? across : along, fy = swap ? along : across;
        const Eigen::Vector2d l = Rbox.inverse() * (xy - scene.box.xy);
        const double gx = std::abs(l.x()) - ox - fx, gy = std::abs(l.y()) - oy - fy;
        return (gx > 0 && gy > 0) ? std::hypot(gx, gy) : std::max(gx, gy);
    };
    for (std::size_t a = 0; a < spots.size(); ++a) {
        if (const double d = fingersToBox(spots[a].xy, spots[a].yaw); d < kBoxMargin) {
            throw std::runtime_error("the open fingers at the " + spots[a].what +
                                     (d < 0 ? " would overlap the box wall by " + mm(-d)
                                            : " would come within " + mm(d) + " of the box wall") +
                                     " (needs " + mm(kBoxMargin) + " clear)");
        }
        for (std::size_t c = a + 1; c < spots.size(); ++c) {
            if (spots[a].block == spots[c].block) continue;
            const double d = (spots[a].xy - spots[c].xy).norm();
            if (d < min_gap) {
                throw std::runtime_error(spots[a].what + " and " + spots[c].what + " are " + mm(d) +
                                         " apart; the open fingers need " + mm(min_gap));
            }
        }
    }
    if (X.check_fit) {  // every slot, with the open fingers in any direction, inside the box
        const double r = std::max(along, half_diag) + 0.005;
        for (int i = 0; i < n; ++i) {
            if (slot_of[i] < 0) continue;
            const Eigen::Vector2d l = Rbox.inverse() * (dest[i].xy - scene.box.xy);
            if (std::abs(l.x()) + r > 0.5 * X.inner_x || std::abs(l.y()) + r > 0.5 * X.inner_y) {
                throw std::runtime_error("box slot " + std::to_string(slot_of[i] + 1) +
                                         " is too close to the box wall for the open fingers (slot_pitch " +
                                         mm(X.slot_pitch) + ")");
            }
        }
        if (n_box > 1 && X.slot_pitch > 0 && X.slot_pitch < min_gap) {
            throw std::runtime_error("box.slot_pitch " + mm(X.slot_pitch) + " is too small for the open fingers (" +
                                     mm(min_gap) + ")");
        }
    }

    const bool square = std::abs(B.size_x - B.size_y) < 1e-3;
    Planner p(cfg, cal, kin, q_start);
    Plan plan;
    plan.tcp = p.tcp();
    plan.table = cal.table;
    const double off1 = tip1 - fingertipRise(G, B.size_x);  // TCP above the held block's bottom
    const double h = B.size_z, stud = B.stud_height;
    const double tBox = p.tableZ(scene.box.xy);
    plan.table_z_at_box = tBox;
    const double box_top = tBox + X.height;

    // One safe travel height for the whole task: above every block (where it
    // starts and where it ends up) and the box walls.
    double top = box_top;
    for (int i = 0; i < n; ++i) {
        top = std::max(top, p.tableZ(scene.blocks[i].pick.xy) + h + stud);
        const double floor = slot_of[i] >= 0 ? p.tableZ(dest[i].xy) + X.floor_thickness : p.tableZ(dest[i].xy);
        top = std::max(top, floor + h + stud);
    }
    const double z_empty = top + M.clearance;          // nothing held
    const double z_held = top + M.clearance + off1;    // the held block's bottom clears everything

    p.riseToHome(plan);
    p.grip(plan, "Open gripper", w_open);
    for (int i = 0; i < n; ++i) {
        const auto& b = scene.blocks[i];
        const std::string name = b.color + " block";
        const double tP = p.tableZ(b.pick.xy);
        {
            std::vector<Pose> t;
            for (double y : p.yaws(b.pick.yaw, square)) t.push_back(p.down(b.pick.xy, tP + off1, y));
            p.move(plan, "Approach " + name, t, z_empty, 1e9, false);
        }
        p.grip(plan, "Grasp " + name, graspCommand(G, B.size_x), true, B.size_x);
        p.setHang(off1);
        {
            std::vector<Pose> t;
            std::vector<double> ys;
            std::string where;
            double floor;
            if (slot_of[i] >= 0) {  // box: any of the four directions (slots are square)
                for (int k = 0; k < 4; ++k) ys.push_back(wrap(scene.box.yaw + G.closing_yaw + k * M_PI / 2));
                const double cur = toolYaw(plan.steps.back().grip.tcp.rotation);
                std::sort(ys.begin(), ys.end(),
                          [&](double a, double c) { return std::abs(wrap(a - cur)) < std::abs(wrap(c - cur)); });
                floor = p.tableZ(dest[i].xy) + X.floor_thickness;
                where = X.slot_pitch == 0 ? std::string("the box") : "box slot " + std::to_string(slot_of[i] + 1);
            } else {
                ys = p.yaws(dest[i].yaw, square);
                floor = p.tableZ(dest[i].xy);
                where = "its place";
            }
            double release_z = floor + M.drop_gap + off1;
            if (slot_of[i] >= 0 && X.drop_height >= 0) {  // drop from a height inside the box
                release_z = std::max(release_z, p.tableZ(dest[i].xy) + X.drop_height);
                if (release_z + 1e-9 > z_held) {
                    throw std::runtime_error("box.drop_height " + mm(X.drop_height) +
                                             " is not below the travel height over the box walls");
                }
            }
            for (double y : ys) t.push_back(p.down(dest[i].xy, release_z, y));
            p.move(plan, "Carry " + name + " to " + where, t, z_held, 1e9, true);
        }
        p.grip(plan, "Release " + name, w_open);
        p.setHang(0.0);
    }
    p.move(plan, "Retreat to home", {p.homePose()}, z_empty, 1e9, false);
    return plan;
}

}  // namespace sac
