#include "sac/ur_kinematics.hpp"

#include <cmath>
#include <stdexcept>

namespace sac {
namespace {

using Eigen::Matrix4d;

// Standard DH link transform.
Matrix4d dhT(double theta, double d, double a, double alpha) {
    const double ct = std::cos(theta), st = std::sin(theta), ca = std::cos(alpha), sa = std::sin(alpha);
    Matrix4d T;
    T << ct, -st * ca, st * sa, a * ct,
         st, ct * ca, -ct * sa, a * st,
         0, sa, ca, d,
         0, 0, 0, 1;
    return T;
}

Matrix4d toMatrix(const Pose& p) {
    Matrix4d T = Matrix4d::Identity();
    T.block<3, 3>(0, 0) = p.rotation;
    T.block<3, 1>(0, 3) = p.position;
    return T;
}

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

constexpr double kAlpha[6] = {M_PI / 2, 0, 0, M_PI / 2, -M_PI / 2, 0};

}  // namespace

Pose UrKinematics::flange(const Joints& q) const {
    const double d[6] = {dh_.d1, 0, 0, dh_.d4, dh_.d5, dh_.d6};
    const double a[6] = {0, dh_.a2, dh_.a3, 0, 0, 0};
    Matrix4d T = Matrix4d::Identity();
    for (int i = 0; i < 6; ++i) T = T * dhT(q[i], d[i], a[i], kAlpha[i]);
    Pose p;
    p.rotation = T.block<3, 3>(0, 0);
    p.position = T.block<3, 1>(0, 3);
    return p;
}

std::vector<Joints> UrKinematics::inverseAll(const Pose& flange_pose) const {
    // Closed form after R. S. Andersen, "Kinematics of a UR5" (Aalborg, 2018).
    const auto& k = dh_;
    const Matrix4d T06 = toMatrix(flange_pose);
    std::vector<Joints> out;

    // theta1: the wrist centre (frame 5 origin) fixes the base rotation.
    const Eigen::Vector4d p05 = T06 * Eigen::Vector4d(0, 0, -k.d6, 1);
    const double r05 = std::hypot(p05.x(), p05.y());
    if (r05 < std::abs(k.d4)) return out;  // wrist centre too close to the base axis
    const double psi = std::atan2(p05.y(), p05.x());
    const double phi = std::acos(k.d4 / r05);

    for (int s1 : {1, -1}) {
        const double t1 = psi + s1 * phi + M_PI / 2;
        const double c1 = std::cos(t1), s1v = std::sin(t1);
        // theta5
        const double p06x = T06(0, 3), p06y = T06(1, 3);
        double c5arg = (p06x * s1v - p06y * c1 - k.d4) / k.d6;
        if (std::abs(c5arg) > 1.0 + 1e-9) continue;
        c5arg = std::clamp(c5arg, -1.0, 1.0);
        for (int s5 : {1, -1}) {
            const double t5 = s5 * std::acos(c5arg);
            const double sin5 = std::sin(t5);
            // theta6 (arbitrary when the wrist is singular: sin5 ~ 0)
            double t6 = 0.0;
            if (std::abs(sin5) > 1e-9) {
                // x / y axes of the base expressed in frame 6 = rows of R06.
                const double Xx = T06(0, 0), Xy = T06(0, 1), Yx = T06(1, 0), Yy = T06(1, 1);
                t6 = std::atan2((-Xy * s1v + Yy * c1) / sin5, (Xx * s1v - Yx * c1) / sin5);
            }
            const Matrix4d T01 = dhT(t1, k.d1, 0, kAlpha[0]);
            const Matrix4d T45 = dhT(t5, k.d5, 0, kAlpha[4]);
            const Matrix4d T56 = dhT(t6, k.d6, 0, kAlpha[5]);
            const Matrix4d T14 = T01.inverse() * T06 * (T45 * T56).inverse();
            const double px = T14(0, 3), pz = T14(1, 3);  // planar arm lies in frame 1's x-y plane
            const double r2 = px * px + pz * pz;
            double c3 = (r2 - k.a2 * k.a2 - k.a3 * k.a3) / (2 * k.a2 * k.a3);
            if (std::abs(c3) > 1.0 + 1e-9) continue;  // out of reach
            c3 = std::clamp(c3, -1.0, 1.0);
            for (int s3 : {1, -1}) {
                const double t3 = s3 * std::acos(c3);
                const double t2 = std::atan2(pz, px) - std::atan2(k.a3 * std::sin(t3), k.a2 + k.a3 * std::cos(t3));
                const Matrix4d T13 = dhT(t2, 0, k.a2, kAlpha[1]) * dhT(t3, 0, k.a3, kAlpha[2]);
                const Matrix4d T34 = T13.inverse() * T14;
                const double t4 = std::atan2(T34(1, 0), T34(0, 0));
                out.push_back({wrap(t1), wrap(t2), wrap(t3), wrap(t4), wrap(t5), wrap(t6)});
            }
        }
    }
    return out;
}

std::optional<Joints> UrKinematics::inverse(const Pose& flange_pose, const Joints& seed) const {
    std::optional<Joints> best;
    double best_cost = 1e18;
    for (Joints q : inverseAll(flange_pose)) {
        for (int i = 0; i < 6; ++i) {
            // Nearest 2*pi equivalent to the seed, kept inside the +-2*pi joint range.
            double v = q[i] + 2 * M_PI * std::round((seed[i] - q[i]) / (2 * M_PI));
            if (v > 2 * M_PI) v -= 2 * M_PI;
            if (v < -2 * M_PI) v += 2 * M_PI;
            q[i] = v;
        }
        double cost = 0.0;
        for (int i = 0; i < 6; ++i) cost += (q[i] - seed[i]) * (q[i] - seed[i]);
        if (cost < best_cost) {
            best_cost = cost;
            best = q;
        }
    }
    return best;
}

Joints toJoints(const std::vector<double>& v) {
    if (v.size() != 6) throw std::invalid_argument("expected 6 joint values");
    return {v[0], v[1], v[2], v[3], v[4], v[5]};
}

std::vector<double> toVector(const Joints& q) { return {q.begin(), q.end()}; }

double maxAbsDiff(const Joints& a, const Joints& b) {
    double m = 0.0;
    for (int i = 0; i < 6; ++i) m = std::max(m, std::abs(a[i] - b[i]));
    return m;
}

}  // namespace sac
