#pragma once
// Smooth Cartesian motions for pick and place, and their conversion to a
// joint trajectory sampled at the control rate.
//
// A pick/place motion goes from one rest pose to another (the gripper acts
// only while the arm is still). It is built from three overlapping 1-D
// profiles, each a 7th-order ("septic") polynomial with zero velocity,
// acceleration AND jerk at both ends, so the motion is C3-continuous:
//
//   z  :  rise  z0 -> z_peak        on [0, Tu]
//   xy :  travel (and yaw / tilt)   on [t1, t1 + Txy]
//   z  :  fall  z_peak -> z1        on [t3, t3 + Td]
//
//   z_peak .........___________..........
//               ,-'      xy     `-.
//   z_clear ..../.................\......   xy starts when the rise crosses
//            |  |                 |  |      z_clear0 and ends exactly when the
//   z0 ______|  |                 |  |___   fall crosses z_clear1, so the
//                                     z1    gripper only moves sideways
//                                           when it is above every obstacle,
//                                           and the last stretch of every
//                                           descent is purely vertical.
//
// The arm never stops at the top: the xy travel overlaps the end of the rise
// and the start of the fall, so the corner is rounded.
//
// Each profile's duration comes from velocity / acceleration / jerk limits.
// The sampled joint trajectory is then checked against Cartesian, joint and
// payload limits, and the whole motion is slowed by ONE uniform time scale
// k >= 1 if needed (velocity / k, acceleration / k^2, jerk / k^3), which
// keeps the geometric path identical.

#include "sac/pose.hpp"
#include "sac/ur_kinematics.hpp"

#include <Eigen/Core>

#include <optional>
#include <string>
#include <vector>

namespace sac {

enum class Profile { Quintic, Septic };

// Normalised rest-to-rest profile s(tau), tau in [0, 1]. deriv = 0..3.
double profile(Profile p, double tau, int deriv);
// Peak |s'|, |s''|, |s'''| over [0, 1].
struct ProfilePeaks { double v, a, j; };
ProfilePeaks profilePeaks(Profile p);
// tau with s(tau) = frac (frac in [0, 1]).
double profileInverse(Profile p, double frac);
// Shortest duration that moves `distance` within the limits (0 for distance 0).
double profileDuration(Profile p, double distance, double vmax, double amax, double jmax);

struct Limits3 {
    double v, a, j;
};

struct CartesianLimits {
    Limits3 linear{0.25, 1.0, 8.0};     // m/s, m/s^2, m/s^3
    Limits3 angular{1.0, 3.0, 20.0};    // rad/s, rad/s^2, rad/s^3
    double horizontal_acc{1e9};         // extra cap on |a_xy| (loose payload), m/s^2
};

struct JointLimits {
    double v{1.0};    // rad/s, every joint
    double a{2.5};    // rad/s^2
    double j{30.0};   // rad/s^3
};

// One rest-to-rest motion (see header comment).
class CartesianMotion {
public:
    // z_clear0 / z_clear1: heights above which sideways motion is allowed at
    // the start / end. z_peak >= both, and >= z0, z1.
    CartesianMotion(const Pose& start, const Pose& end, double z_clear0, double z_clear1, double z_peak,
                    const CartesianLimits& lim, Profile prof = Profile::Septic);

    struct State {
        Pose pose;
        Eigen::Vector3d vel{Eigen::Vector3d::Zero()}, acc{Eigen::Vector3d::Zero()}, jerk{Eigen::Vector3d::Zero()};
        double ang_vel{0.0}, ang_acc{0.0}, ang_jerk{0.0};  // magnitudes (rotation is about one fixed axis)
    };
    [[nodiscard]] State at(double t) const;
    [[nodiscard]] double duration() const { return k_ * T_; }

    // Uniformly slow the motion down (k >= 1).
    void setTimeScale(double k) { k_ = k; }
    [[nodiscard]] double timeScale() const { return k_; }

    // Times (unscaled) of the xy window, for tests / reports.
    [[nodiscard]] double xyStart() const { return k_ * t1_; }
    [[nodiscard]] double xyEnd() const { return k_ * (t1_ + Txy_); }
    [[nodiscard]] double zClear0() const { return zc0_; }
    [[nodiscard]] double zClear1() const { return zc1_; }

private:
    Profile prof_;
    Pose start_, end_;
    double zc0_, zc1_, zpk_;
    double Tu_{0}, t1_{0}, Txy_{0}, t3_{0}, Td_{0}, T_{0};
    Eigen::Vector3d rot_axis_{Eigen::Vector3d::UnitZ()};  // in the start tool frame
    double rot_angle_{0.0};
    double k_{1.0};
};

// A motion sampled at the control period, with IK solved at every sample.
struct JointTrajectory {
    double dt{0.008};
    std::vector<Joints> q;
    std::vector<Pose> tcp;           // planned TCP pose per sample
    std::vector<Eigen::Vector3d> tcp_vel;

    [[nodiscard]] double duration() const { return q.empty() ? 0.0 : dt * static_cast<double>(q.size() - 1); }
};

struct MotionStats {
    double duration{0}, time_scale{1};
    double peak_lin_v{0}, peak_lin_a{0}, peak_lin_j{0}, peak_horiz_a{0};
    double peak_ang_v{0};
    double peak_joint_v{0}, peak_joint_a{0}, peak_joint_j{0};
    double min_z{0}, max_z{0};
};

struct SampleOptions {
    double dt{0.008};
    CartesianLimits cart;
    JointLimits joint;
    // Optional per-joint [min, max] (rad); empty = only the +-2*pi UR range.
    std::vector<double> joint_min, joint_max;
};

// Samples the motion, solves IK continuously from `seed`, finds the time
// scale that satisfies every limit, and resamples. Throws std::runtime_error
// with a readable reason if the motion is unreachable, crosses a singularity
// or leaves the joint range.
JointTrajectory sampleMotion(CartesianMotion& motion, const UrKinematics& kin, const Pose& tcp_in_flange,
                             const Joints& seed, const SampleOptions& opt, MotionStats* stats = nullptr);

// Tool pointing straight down with the tool x axis at `yaw` (base frame).
Eigen::Matrix3d toolDown(double yaw);
// Yaw of the tool x axis projected on the base xy plane.
double toolYaw(const Eigen::Matrix3d& R);

}  // namespace sac
