#include "sac/trajectory.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace sac {

// ---------------------------------------------------------------------------
// 1-D rest-to-rest profiles
// ---------------------------------------------------------------------------
double profile(Profile p, double t, int deriv) {
    if (t <= 0.0) return 0.0;
    if (t >= 1.0) return deriv == 0 ? 1.0 : 0.0;
    const double t2 = t * t, t3 = t2 * t, t4 = t3 * t;
    if (p == Profile::Quintic) {
        switch (deriv) {
            case 0: return t3 * (10 - 15 * t + 6 * t2);
            case 1: return 30 * t2 - 60 * t3 + 30 * t4;
            case 2: return 60 * t - 180 * t2 + 120 * t3;
            default: return 60 - 360 * t + 360 * t2;
        }
    }
    switch (deriv) {  // septic: s = 35t^4 - 84t^5 + 70t^6 - 20t^7
        case 0: return t4 * (35 - 84 * t + 70 * t2 - 20 * t3);
        case 1: return 140 * t3 - 420 * t4 + 420 * t4 * t - 140 * t4 * t2;
        case 2: return 420 * t2 - 1680 * t3 + 2100 * t4 - 840 * t4 * t;
        default: return 840 * t - 5040 * t2 + 8400 * t3 - 4200 * t4;
    }
}

ProfilePeaks profilePeaks(Profile p) {
    static const auto compute = [](Profile pr) {
        ProfilePeaks k{0, 0, 0};
        for (int i = 0; i <= 20000; ++i) {
            // include the end points (quintic jerk peaks there)
            const double t = std::clamp(i / 20000.0, 1e-12, 1.0 - 1e-12);
            k.v = std::max(k.v, std::abs(profile(pr, t, 1)));
            k.a = std::max(k.a, std::abs(profile(pr, t, 2)));
            k.j = std::max(k.j, std::abs(profile(pr, t, 3)));
        }
        return k;
    };
    static const ProfilePeaks quintic = compute(Profile::Quintic);
    static const ProfilePeaks septic = compute(Profile::Septic);
    return p == Profile::Quintic ? quintic : septic;
}

double profileInverse(Profile p, double frac) {
    frac = std::clamp(frac, 0.0, 1.0);
    double lo = 0.0, hi = 1.0;
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        (profile(p, mid, 0) < frac ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

double profileDuration(Profile p, double distance, double vmax, double amax, double jmax) {
    distance = std::abs(distance);
    if (distance < 1e-12) return 0.0;
    const ProfilePeaks k = profilePeaks(p);
    return std::max({distance * k.v / vmax, std::sqrt(distance * k.a / amax), std::cbrt(distance * k.j / jmax)});
}

namespace {

// d^n/dt^n of  D * s((t - t0) / T)
double axis(Profile p, double D, double t0, double T, double t, int n) {
    if (T <= 0.0) return (n == 0 && t >= t0) ? D : 0.0;
    return D * profile(p, (t - t0) / T, n) / std::pow(T, n);
}

std::string fmtPose(const Pose& p) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(1) << "(" << p.position.x() * 1e3 << ", " << p.position.y() * 1e3 << ", "
      << p.position.z() * 1e3 << ") mm";
    return s.str();
}

}  // namespace

// ---------------------------------------------------------------------------
// CartesianMotion
// ---------------------------------------------------------------------------
CartesianMotion::CartesianMotion(const Pose& start, const Pose& end, double z_clear0, double z_clear1,
                                 double z_peak, const CartesianLimits& lim, Profile prof)
    : prof_(prof), start_(start), end_(end), zc0_(z_clear0), zc1_(z_clear1) {
    const double z0 = start.position.z(), z1 = end.position.z();
    zpk_ = std::max({z_peak, z0, z1});
    if (zpk_ < std::max(zc0_, zc1_) - 1e-9) throw std::invalid_argument("z_peak below a clearance height");
    const auto& L = lim.linear;
    Tu_ = profileDuration(prof_, zpk_ - z0, L.v, L.a, L.j);
    Td_ = profileDuration(prof_, zpk_ - z1, L.v, L.a, L.j);

    const double dxy = (end.position - start.position).head<2>().norm();
    const Eigen::AngleAxisd rel(start.rotation.transpose() * end.rotation);
    rot_angle_ = rel.angle();
    rot_axis_ = rel.axis();
    Txy_ = std::max(profileDuration(prof_, dxy, L.v, std::min(L.a, lim.horizontal_acc), L.j),
                    profileDuration(prof_, rot_angle_, lim.angular.v, lim.angular.a, lim.angular.j));

    // Sideways motion starts when the rise passes z_clear0 ...
    t1_ = (z0 >= zc0_) ? 0.0 : Tu_ * profileInverse(prof_, (zc0_ - z0) / (zpk_ - z0));
    const double t2 = t1_ + Txy_;
    // ... and ends no later than the fall passes z_clear1.
    const double fall_to_clear = (z1 >= zc1_) ? Td_ : Td_ * profileInverse(prof_, (zpk_ - zc1_) / (zpk_ - z1));
    t3_ = std::max(Tu_, t2 - fall_to_clear);  // the fall never overlaps the rise
    T_ = std::max(t3_ + Td_, t2);
}

CartesianMotion::State CartesianMotion::at(double t_real) const {
    const double t = std::clamp(t_real / k_, 0.0, T_);
    const double z0 = start_.position.z(), z1 = end_.position.z();
    const Eigen::Vector2d dxy = (end_.position - start_.position).head<2>();
    const double dxy_n = dxy.norm();
    const Eigen::Vector2d dir = dxy_n > 1e-12 ? Eigen::Vector2d(dxy / dxy_n) : Eigen::Vector2d::Zero();

    State s;
    Eigen::Vector3d d[4];
    for (int n = 0; n < 4; ++n) {
        const double z = axis(prof_, zpk_ - z0, 0.0, Tu_, t, n) - axis(prof_, zpk_ - z1, t3_, Td_, t, n);
        const double r = axis(prof_, dxy_n, t1_, Txy_, t, n);
        d[n] = Eigen::Vector3d(dir.x() * r, dir.y() * r, z) / std::pow(k_, n);
    }
    s.pose.position = start_.position + d[0];
    s.vel = d[1];
    s.acc = d[2];
    s.jerk = d[3];

    const double frac = axis(prof_, 1.0, t1_, Txy_, t, 0);
    s.pose.rotation = start_.rotation * Eigen::AngleAxisd(rot_angle_ * frac, rot_axis_).toRotationMatrix();
    s.ang_vel = std::abs(axis(prof_, rot_angle_, t1_, Txy_, t, 1)) / k_;
    s.ang_acc = std::abs(axis(prof_, rot_angle_, t1_, Txy_, t, 2)) / (k_ * k_);
    s.ang_jerk = std::abs(axis(prof_, rot_angle_, t1_, Txy_, t, 3)) / (k_ * k_ * k_);
    if (t >= T_) {  // land exactly on the target
        s.pose = end_;
    }
    return s;
}

// ---------------------------------------------------------------------------
// Sampling + IK + limits
// ---------------------------------------------------------------------------
namespace {

struct Pass {
    JointTrajectory traj;
    MotionStats st;
};

Pass samplePass(const CartesianMotion& m, const UrKinematics& kin, const Pose& tcp, const Joints& seed,
                const SampleOptions& opt) {
    Pass out;
    auto& tr = out.traj;
    auto& st = out.st;
    tr.dt = opt.dt;
    const double T = m.duration();
    const auto n = static_cast<std::size_t>(std::ceil(T / opt.dt - 1e-9)) + 1;
    const Pose tcp_inv = tcp.inverse();
    Joints prev = seed;
    st.min_z = 1e9;
    st.max_z = -1e9;
    for (std::size_t i = 0; i < n; ++i) {
        const double t = std::min(static_cast<double>(i) * opt.dt, T);
        const auto s = m.at(t);
        const auto q = kin.inverse(s.pose * tcp_inv, prev);
        if (!q) throw std::runtime_error("unreachable pose " + fmtPose(s.pose) + " at t = " + std::to_string(t) + " s");
        if (i > 0 && maxAbsDiff(*q, prev) > 0.25) {
            throw std::runtime_error("joint solution jumps near " + fmtPose(s.pose) +
                                     " (singularity or joint-range wrap)");
        }
        for (int j = 0; j < 6; ++j) {
            const double lo = opt.joint_min.empty() ? -2 * M_PI : opt.joint_min[j];
            const double hi = opt.joint_max.empty() ? 2 * M_PI : opt.joint_max[j];
            if ((*q)[j] < lo || (*q)[j] > hi) {
                std::ostringstream e;
                e << std::fixed << std::setprecision(1) << "joint " << j << " = " << (*q)[j] * 180 / M_PI
                  << " deg leaves its allowed range [" << lo * 180 / M_PI << ", " << hi * 180 / M_PI << "] near "
                  << fmtPose(s.pose);
                throw std::runtime_error(e.str());
            }
        }
        prev = *q;
        tr.q.push_back(*q);
        tr.tcp.push_back(s.pose);
        tr.tcp_vel.push_back(s.vel);
        st.peak_lin_v = std::max(st.peak_lin_v, s.vel.norm());
        st.peak_lin_a = std::max(st.peak_lin_a, s.acc.norm());
        st.peak_lin_j = std::max(st.peak_lin_j, s.jerk.norm());
        st.peak_horiz_a = std::max(st.peak_horiz_a, s.acc.head<2>().norm());
        st.peak_ang_v = std::max(st.peak_ang_v, s.ang_vel);
        st.min_z = std::min(st.min_z, s.pose.position.z());
        st.max_z = std::max(st.max_z, s.pose.position.z());
    }
    // Joint derivatives by central differences (IK is exact, so these are clean).
    const double dt = opt.dt;
    const auto& q = tr.q;
    for (std::size_t i = 1; i + 1 < q.size(); ++i) {
        for (int j = 0; j < 6; ++j) {
            st.peak_joint_v = std::max(st.peak_joint_v, std::abs(q[i + 1][j] - q[i - 1][j]) / (2 * dt));
            st.peak_joint_a = std::max(st.peak_joint_a, std::abs(q[i + 1][j] - 2 * q[i][j] + q[i - 1][j]) / (dt * dt));
            if (i >= 2 && i + 2 < q.size()) {
                const double jj = (q[i + 2][j] - 2 * q[i + 1][j] + 2 * q[i - 1][j] - q[i - 2][j]) / (2 * dt * dt * dt);
                st.peak_joint_j = std::max(st.peak_joint_j, std::abs(jj));
            }
        }
    }
    st.duration = T;
    st.time_scale = m.timeScale();
    return out;
}

}  // namespace

JointTrajectory sampleMotion(CartesianMotion& motion, const UrKinematics& kin, const Pose& tcp, const Joints& seed,
                             const SampleOptions& opt, MotionStats* stats) {
    motion.setTimeScale(1.0);
    const Pass first = samplePass(motion, kin, tcp, seed, opt);
    const auto& s = first.st;
    const auto& c = opt.cart;
    const auto& jl = opt.joint;
    const double kv = std::max({s.peak_lin_v / c.linear.v, s.peak_ang_v / c.angular.v, s.peak_joint_v / jl.v});
    const double ka = std::sqrt(std::max({s.peak_lin_a / c.linear.a, s.peak_horiz_a / c.horizontal_acc,
                                          s.peak_joint_a / jl.a}));
    const double kj = std::cbrt(std::max(s.peak_lin_j / c.linear.j, s.peak_joint_j / jl.j));
    const double k = std::max({1.0, kv, ka, kj});
    if (k <= 1.0) {
        if (stats) *stats = first.st;
        return first.traj;
    }
    motion.setTimeScale(k * 1.002);
    Pass second = samplePass(motion, kin, tcp, seed, opt);
    if (stats) *stats = second.st;
    return std::move(second.traj);
}

Eigen::Matrix3d toolDown(double yaw) {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

double toolYaw(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }

}  // namespace sac
