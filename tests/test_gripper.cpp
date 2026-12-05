// Tests for the gripper protocol and hold/toggle control (no hardware needed).
#include "sac/gripper.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <thread>

namespace {

int g_failures = 0;

void check(bool cond, const char* what) {
    std::printf("[%s] %s\n", cond ? " OK " : "FAIL", what);
    if (!cond) ++g_failures;
}

void settle() { std::this_thread::sleep_for(std::chrono::milliseconds(80)); }

void testCrc() {
    const std::string s = "123456789";
    check(sac::modbusCrc16({s.begin(), s.end()}) == 0x4B37, "Modbus CRC-16 standard check value");
}

void testCloseFrame() {
    // Robotiq "go to 255 (closed), speed 255, force 150" for slave 9, as sent
    // by the LeRobot driver.
    const auto f = sac::modbusWriteRegisters(9, 0x03E8, {0x0900, 255, (255 << 8) | 150});
    const std::vector<std::uint8_t> want{0x09, 0x10, 0x03, 0xE8, 0x00, 0x03, 0x06, 0x09, 0x00,
                                         0x00, 0xFF, 0xFF, 0x96, 0x82, 0x07};
    check(f == want, "write-registers frame for a close command");
}

void testStatus() {
    // Read gripper status: slave 9, function 4, 3 registers from 0x07D0.
    const auto f = sac::modbusReadInputRegisters(9, 0x07D0, 3);
    const std::vector<std::uint8_t> want{0x09, 0x04, 0x07, 0xD0, 0x00, 0x03, 0xB1, 0xCE};
    check(f == want, "read-status frame");
    // 0xF9 = gACT | gGTO | gSTA 3 | gOBJ 3; fault 0, request 0xE6, position 0xE5, current 0x0A
    const auto s = sac::parseRobotiqStatus({0xF9, 0x00, 0x00, 0xE6, 0xE5, 0x0A});
    check(s.activated && s.go && s.activation == 3 && s.object == 3 && s.position_request == 0xE6 &&
              s.position == 0xE5 && s.current == 0x0A,
          "status bytes decode");
    check(sac::parseRobotiqStatus({0xB9, 0, 0, 0xFF, 0xC8, 0}).object == 2, "object-detected (closing) decodes");
}

void testHoldMode() {
    auto sim = std::make_unique<sac::SimGripper>();
    sac::SimGripper* g = sim.get();
    std::atomic<bool> space{false};
    std::atomic<bool> readable{true};
    sac::GripperControl c(std::move(sim), [&]() -> std::optional<bool> {
        if (!readable) return std::nullopt;
        return space.load();
    }, 5);
    settle();
    check(c.holdMode(), "reader given -> hold mode");
    check(!g->closed() && !c.closed() && g->commands() == 1, "starts open with one command");
    space = true;
    settle();
    check(g->closed() && c.closed(), "holding Space closes");
    const int n = g->commands();
    settle();
    check(g->commands() == n, "no repeated commands while held");
    readable = false;
    space = false;
    settle();
    check(g->closed(), "unreadable key state keeps the gripper closed");
    readable = true;
    settle();
    check(!g->closed() && !c.closed(), "releasing Space opens");
}

void testToggleMode() {
    auto sim = std::make_unique<sac::SimGripper>();
    sac::SimGripper* g = sim.get();
    sac::GripperControl c(std::move(sim), {}, 5);
    settle();
    check(!c.holdMode() && !g->closed(), "no reader -> toggle mode, starts open");
    c.toggle();
    settle();
    check(g->closed(), "toggle closes");
    c.toggle();
    settle();
    check(!g->closed(), "toggle opens again");
}

class FailingGripper final : public sac::Gripper {
public:
    std::string name() const override { return "failing"; }
    void setClosed(bool) override { throw std::runtime_error("port gone"); }
};

void testFailure() {
    sac::GripperControl c(std::make_unique<FailingGripper>(), {}, 5);
    settle();
    const auto err = c.takeError();
    check(c.failed() && err && *err == "port gone", "gripper error is reported once");
    check(!c.takeError(), "error cleared after reading");
}

}  // namespace

int main() {
    testCrc();
    testCloseFrame();
    testStatus();
    testHoldMode();
    testToggleMode();
    testFailure();
    std::printf("%s (%d failure%s)\n", g_failures ? "FAILED" : "ALL PASSED", g_failures, g_failures == 1 ? "" : "s");
    return g_failures ? 1 : 0;
}
