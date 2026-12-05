#include "sac/calibration.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sac {

// ---------------------------------------------------------------------------
// Pivot calibration
// ---------------------------------------------------------------------------
PivotResult solvePivotCalibration(const std::vector<Pose>& flange_poses) {
    const auto n = static_cast<Eigen::Index>(flange_poses.size());
    if (n < 4) {
        throw std::invalid_argument("Pivot calibration needs at least 4 poses");
    }

    Eigen::MatrixXd A(3 * n, 6);
    Eigen::VectorXd b(3 * n);
    for (Eigen::Index i = 0; i < n; ++i) {
        const auto& P = flange_poses[static_cast<std::size_t>(i)];
        A.block<3, 3>(3 * i, 0) = P.rotation;
        A.block<3, 3>(3 * i, 3) = -Eigen::Matrix3d::Identity();
        b.segment<3>(3 * i) = -P.position;
    }

    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Eigen::VectorXd x = svd.solve(b);

    PivotResult r;
    r.tcp_offset = x.head<3>();
    r.pivot_point = x.tail<3>();

    Eigen::Matrix3d R_mean = Eigen::Matrix3d::Zero();
    for (const auto& P : flange_poses) R_mean += P.rotation;
    R_mean /= static_cast<double>(n);
    Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
    for (const auto& P : flange_poses) {
        const Eigen::Matrix3d D = P.rotation - R_mean;
        normal += D.transpose() * D;
    }
    const double lambda_min = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(normal).eigenvalues()(0);
    r.orientation_spread_deg =
        std::sqrt(std::max(lambda_min, 0.0) / static_cast<double>(n)) * 180.0 / M_PI;

    double sum_sq = 0.0;
    for (const auto& P : flange_poses) {
        const double e = (P.rotation * r.tcp_offset + P.position - r.pivot_point).norm();
        sum_sq += e * e;
        r.max_residual = std::max(r.max_residual, e);
    }
    r.rms_residual = std::sqrt(sum_sq / static_cast<double>(n));
    return r;
}

// ---------------------------------------------------------------------------
// Plane
// ---------------------------------------------------------------------------
double Plane::heightAt(double x, double y) const {
    if (std::abs(normal.z()) < 1e-6) {
        throw std::runtime_error("Plane is vertical; height is undefined");
    }
    return (offset - normal.x() * x - normal.y() * y) / normal.z();
}

double Plane::signedDistance(const Eigen::Vector3d& p) const {
    return normal.dot(p) - offset;
}

double Plane::tiltDeg() const {
    const double c = std::clamp(normal.dot(Eigen::Vector3d::UnitZ()), -1.0, 1.0);
    return std::acos(c) * 180.0 / M_PI;
}

PlaneFitResult fitPlane(const std::vector<Eigen::Vector3d>& points) {
    if (points.size() < 3) {
        throw std::invalid_argument("Plane fit needs at least 3 points");
    }
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const auto& p : points) centroid += p;
    centroid /= static_cast<double>(points.size());

    Eigen::MatrixXd M(static_cast<Eigen::Index>(points.size()), 3);
    for (std::size_t i = 0; i < points.size(); ++i) {
        M.row(static_cast<Eigen::Index>(i)) = (points[i] - centroid).transpose();
    }
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(M, Eigen::ComputeThinV);
    const auto& s = svd.singularValues();
    // Second singular value ~0 means the points lie on a line.
    if (s(1) < 1e-4 * std::max(s(0), 1e-12)) {
        throw std::invalid_argument("Plane fit points are (nearly) collinear; spread them out");
    }

    Eigen::Vector3d nrm = svd.matrixV().col(2).normalized();  // least-variance direction
    if (nrm.z() < 0.0) nrm = -nrm;                           // point up

    PlaneFitResult r;
    r.plane.normal = nrm;
    r.plane.offset = nrm.dot(centroid);

    double sum_sq = 0.0;
    for (const auto& p : points) {
        const double e = std::abs(r.plane.signedDistance(p));
        sum_sq += e * e;
        r.max_residual = std::max(r.max_residual, e);
    }
    r.rms_residual = std::sqrt(sum_sq / static_cast<double>(points.size()));
    return r;
}

// ---------------------------------------------------------------------------
// Workspace bounds
// ---------------------------------------------------------------------------
bool WorkspaceBounds::contains(const Eigen::Vector3d& p) const {
    return (p.array() >= min.array()).all() && (p.array() <= max.array()).all();
}

Eigen::Vector3d WorkspaceBounds::clamp(const Eigen::Vector3d& p) const {
    return p.cwiseMax(min).cwiseMin(max);
}

WorkspaceBounds computeWorkspaceBounds(const std::vector<Eigen::Vector3d>& corner_points,
                                       const Plane& table,
                                       double z_ceiling,
                                       const WorkspaceParams& params) {
    if (corner_points.size() < 3) {
        throw std::invalid_argument("Workspace needs at least 3 boundary points");
    }

    Eigen::Vector2d lo = corner_points.front().head<2>();
    Eigen::Vector2d hi = lo;
    for (const auto& p : corner_points) {
        lo = lo.cwiseMin(p.head<2>());
        hi = hi.cwiseMax(p.head<2>());
    }
    lo.array() += params.xy_margin;
    hi.array() -= params.xy_margin;
    if ((lo.array() >= hi.array()).any()) {
        throw std::runtime_error("Workspace x/y extent is smaller than twice the margin");
    }

    // A plane over a rectangle peaks at one of its corners.
    double table_peak = -1e9;
    for (double x : {lo.x(), hi.x()}) {
        for (double y : {lo.y(), hi.y()}) {
            table_peak = std::max(table_peak, table.heightAt(x, y));
        }
    }

    WorkspaceBounds wb;
    wb.min = Eigen::Vector3d(lo.x(), lo.y(), table_peak + params.z_margin);
    wb.max = Eigen::Vector3d(hi.x(), hi.y(), z_ceiling);
    if (wb.max.z() <= wb.min.z()) {
        throw std::runtime_error("Workspace ceiling is below the table floor + margin");
    }
    return wb;
}

// ---------------------------------------------------------------------------
// Joint envelope
// ---------------------------------------------------------------------------
bool JointEnvelope::contains(const std::vector<double>& q) const {
    if (q.size() != min.size()) return false;
    for (std::size_t j = 0; j < q.size(); ++j) {
        if (q[j] < min[j] || q[j] > max[j]) return false;
    }
    return true;
}

JointEnvelope computeJointEnvelope(const std::vector<std::vector<double>>& configs, double pad_rad) {
    JointEnvelope env;
    env.pad_rad = pad_rad;
    if (configs.empty()) return env;
    env.min = configs.front();
    env.max = configs.front();
    for (const auto& q : configs) {
        if (q.size() != env.min.size()) throw std::invalid_argument("Joint vectors differ in length");
        for (std::size_t j = 0; j < q.size(); ++j) {
            env.min[j] = std::min(env.min[j], q[j]);
            env.max[j] = std::max(env.max[j], q[j]);
        }
    }
    for (std::size_t j = 0; j < env.min.size(); ++j) {
        env.min[j] -= pad_rad;
        env.max[j] += pad_rad;
    }
    return env;
}

}  // namespace sac
