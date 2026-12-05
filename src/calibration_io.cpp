#include "sac/calibration_io.hpp"

#include <nlohmann/json.hpp>

#include <fstream>
#include <stdexcept>

namespace sac {
namespace {

using nlohmann::json;

json vec(const Eigen::Vector3d& v) { return json::array({v.x(), v.y(), v.z()}); }

Eigen::Vector3d vec(const json& j) {
    return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}

json points(const std::vector<Eigen::Vector3d>& pts) {
    json a = json::array();
    for (const auto& p : pts) a.push_back(vec(p));
    return a;
}

std::vector<Eigen::Vector3d> points(const json& j) {
    std::vector<Eigen::Vector3d> out;
    for (const auto& p : j) out.push_back(vec(p));
    return out;
}

}  // namespace

void saveCalibration(const CalibrationData& d, const std::filesystem::path& path) {
    json j;
    j["meta"] = {{"robot_ip", d.robot_ip}, {"timestamp", d.timestamp}, {"units", "metres, radians, robot base frame"}};
    j["tcp"] = {
        {"offset_xyz", vec(d.tcp_offset)},
        {"rotvec", vec(d.tcp_rotvec)},
        {"ur_tcp_pose", {d.tcp_offset.x(), d.tcp_offset.y(), d.tcp_offset.z(),
                         d.tcp_rotvec.x(), d.tcp_rotvec.y(), d.tcp_rotvec.z()}},
        {"rms_residual_m", d.tcp_rms_residual},
    };
    j["table"] = {
        {"normal", vec(d.table.normal)},
        {"offset", d.table.offset},
        {"tilt_deg", d.table.tiltDeg()},
        {"rms_residual_m", d.table_rms_residual},
        {"points", points(d.table_points)},
    };
    j["workspace"] = {
        {"min", vec(d.workspace.min)},
        {"max", vec(d.workspace.max)},
        {"min_tcp_z", d.minTcpZ()},
        {"xy_margin_m", d.params.xy_margin},
        {"z_margin_m", d.params.z_margin},
        {"boundary_points", points(d.boundary_points)},
    };

    j["joints"] = {
        {"envelope_min_rad", d.joint_envelope.min},
        {"envelope_max_rad", d.joint_envelope.max},
        {"envelope_pad_rad", d.joint_envelope.pad_rad},
        {"recorded_rad", d.recorded_joints},
    };

    std::ofstream f(path);
    if (!f) throw std::runtime_error("Cannot write " + path.string());
    f << j.dump(2) << '\n';
}

CalibrationData loadCalibration(const std::filesystem::path& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("Cannot read " + path.string());
    const json j = json::parse(f);

    CalibrationData d;
    d.robot_ip = j.at("meta").value("robot_ip", "");
    d.timestamp = j.at("meta").value("timestamp", "");

    d.tcp_offset = vec(j.at("tcp").at("offset_xyz"));
    d.tcp_rotvec = vec(j.at("tcp").at("rotvec"));
    d.tcp_rms_residual = j.at("tcp").value("rms_residual_m", 0.0);

    d.table.normal = vec(j.at("table").at("normal"));
    d.table.offset = j.at("table").at("offset").get<double>();
    d.table_rms_residual = j.at("table").value("rms_residual_m", 0.0);
    d.table_points = points(j.at("table").value("points", json::array()));

    d.workspace.min = vec(j.at("workspace").at("min"));
    d.workspace.max = vec(j.at("workspace").at("max"));
    d.params.xy_margin = j.at("workspace").value("xy_margin_m", d.params.xy_margin);
    d.params.z_margin = j.at("workspace").value("z_margin_m", d.params.z_margin);
    d.boundary_points = points(j.at("workspace").value("boundary_points", json::array()));

    if (j.contains("joints")) {
        const auto& jj = j.at("joints");
        d.joint_envelope.min = jj.value("envelope_min_rad", std::vector<double>{});
        d.joint_envelope.max = jj.value("envelope_max_rad", std::vector<double>{});
        d.joint_envelope.pad_rad = jj.value("envelope_pad_rad", 0.0);
        d.recorded_joints = jj.value("recorded_rad", std::vector<std::vector<double>>{});
    }
    return d;
}

}  // namespace sac
