#include "sac/progress.hpp"

#include <nlohmann/json.hpp>

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace sac {
namespace {

using nlohmann::json;

json vec(const Eigen::Vector3d& v) { return json::array({v.x(), v.y(), v.z()}); }

Eigen::Vector3d vec(const json& j) {
    return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}

json samples(const std::vector<Sample>& v) {
    json a = json::array();
    for (const auto& s : v) a.push_back({{"ur_pose", s.pose.toUr()}, {"q", s.q}});
    return a;
}

std::vector<Sample> samples(const json& j) {
    std::vector<Sample> out;
    for (const auto& s : j) {
        out.push_back({Pose::fromUr(s.at("ur_pose").get<std::vector<double>>()), s.at("q").get<std::vector<double>>()});
    }
    return out;
}

}  // namespace

std::string CalibProgress::summary(int table_n, int boundary_n) const {
    std::ostringstream s;
    if (tcp_offset) s << "TCP done";
    else s << "TCP pivot " << pivot.size() << " points";
    s << "  ·  table " << table.size() << "/" << table_n << (table_accepted ? " (accepted)" : "");
    s << "  ·  boundary " << boundary.size() << "/" << boundary_n;
    s << "  ·  ceiling " << (ceiling.empty() ? "not yet" : "done");
    return s.str();
}

std::filesystem::path progressPathFor(const std::filesystem::path& out) {
    std::filesystem::path p = out;
    return p.replace_extension(".progress.json");
}

void saveProgress(const CalibProgress& p, const std::filesystem::path& path) {
    json j;
    j["robot_ip"] = p.robot_ip;
    j["saved_at"] = p.saved_at;
    j["tcp_guess"] = vec(p.tcp_guess);
    j["pivot"] = samples(p.pivot);
    j["tcp_offset"] = p.tcp_offset ? vec(*p.tcp_offset) : json(nullptr);
    j["tcp_rms_residual_m"] = p.tcp_rms_residual;
    j["table"] = samples(p.table);
    j["table_accepted"] = p.table_accepted;
    j["boundary"] = samples(p.boundary);
    j["ceiling"] = samples(p.ceiling);

    std::filesystem::path tmp = path;
    tmp += ".tmp";
    {
        std::ofstream f(tmp);
        if (!f) throw std::runtime_error("Cannot write " + tmp.string());
        f << j.dump(2) << '\n';
        if (!f.flush()) throw std::runtime_error("Cannot write " + tmp.string());
    }
    std::filesystem::rename(tmp, path);
}

CalibProgress loadProgress(const std::filesystem::path& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("Cannot read " + path.string());
    const json j = json::parse(f);
    CalibProgress p;
    p.robot_ip = j.value("robot_ip", "");
    p.saved_at = j.value("saved_at", "");
    p.tcp_guess = vec(j.at("tcp_guess"));
    p.pivot = samples(j.at("pivot"));
    if (!j.at("tcp_offset").is_null()) p.tcp_offset = vec(j.at("tcp_offset"));
    p.tcp_rms_residual = j.value("tcp_rms_residual_m", 0.0);
    p.table = samples(j.at("table"));
    p.table_accepted = j.value("table_accepted", false);
    p.boundary = samples(j.at("boundary"));
    p.ceiling = samples(j.at("ceiling"));
    return p;
}

}  // namespace sac
