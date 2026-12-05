#pragma once
// Gripper support for the calibration tool: hold Space = closed, release = open.
//
// RobotiqSerialGripper talks Modbus RTU to a Robotiq 2F over a USB-RS485
// adapter (same protocol and defaults as the lerobot-so101-ur5 UR5 driver).
// GripperControl runs a small background thread that reads the Space key
// state and commands the gripper only when that state changes.

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace sac {

class Gripper {
public:
    virtual ~Gripper() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    virtual void setClosed(bool closed) = 0;
};

// Records commands only (simulation / keyboard practice).
class SimGripper final : public Gripper {
public:
    [[nodiscard]] std::string name() const override { return "simulated gripper"; }
    void setClosed(bool closed) override { closed_ = closed; ++commands_; }
    [[nodiscard]] bool closed() const { return closed_; }
    [[nodiscard]] int commands() const { return commands_; }

private:
    std::atomic<bool> closed_{false};
    std::atomic<int> commands_{0};
};

struct RobotiqSerialConfig {
    std::string port{"/dev/serial/by-id/usb-FTDI_USB_TO_RS-485_DAWYT952-if00-port0"};
    int baudrate{115200};
    std::uint8_t slave_id{9};
    std::uint8_t speed{255};
    std::uint8_t force{150};
    std::uint8_t closed_position{255};  // Robotiq: 255 = fully closed
    std::uint8_t open_position{0};
};

// Decoded Robotiq 2F input registers (0x07D0..0x07D2).
struct RobotiqStatus {
    bool activated{false};   // gACT
    bool go{false};          // gGTO
    int activation{0};       // gSTA: 3 = activation complete
    int object{0};           // gOBJ: 0 moving, 1 stopped opening (contact), 2 stopped closing (object), 3 at target
    int fault{0};            // gFLT
    int position_request{0}; // echo of rPR
    int position{0};         // gPO, 0 = open .. 255 = closed
    int current{0};          // gCU (x 10 mA)
};
RobotiqStatus parseRobotiqStatus(const std::vector<std::uint8_t>& six_bytes);

class RobotiqSerialGripper final : public Gripper {
public:
    // Opens the port and activates the gripper (it may open/close once).
    explicit RobotiqSerialGripper(RobotiqSerialConfig cfg);
    ~RobotiqSerialGripper() override;
    RobotiqSerialGripper(const RobotiqSerialGripper&) = delete;
    RobotiqSerialGripper& operator=(const RobotiqSerialGripper&) = delete;

    [[nodiscard]] std::string name() const override { return "Robotiq 2F on " + cfg_.port; }
    void setClosed(bool closed) override;
    // Go to `position` (0 open .. 255 closed) with the given speed / force.
    void command(std::uint8_t position, std::uint8_t speed, std::uint8_t force);
    RobotiqStatus status();

private:
    void writeRegisters(std::uint16_t start, const std::vector<std::uint16_t>& values);
    std::vector<std::uint8_t> readReply(std::size_t expected, int timeout_ms);

    RobotiqSerialConfig cfg_;
    int fd_{-1};
};

// Modbus RTU helpers (exposed for tests).
std::uint16_t modbusCrc16(const std::vector<std::uint8_t>& data);
std::vector<std::uint8_t> modbusWriteRegisters(std::uint8_t slave, std::uint16_t start,
                                               const std::vector<std::uint16_t>& values);
std::vector<std::uint8_t> modbusReadInputRegisters(std::uint8_t slave, std::uint16_t start, std::uint16_t count);

// Returns the physical Space key state, or nullopt if it cannot be read.
using KeyStateReader = std::function<std::optional<bool>()>;

class GripperControl {
public:
    // held_reader empty -> toggle mode (Space toggles; call toggle()).
    GripperControl(std::unique_ptr<Gripper> gripper, KeyStateReader held_reader,
                   int poll_ms = 20);
    ~GripperControl();
    GripperControl(const GripperControl&) = delete;
    GripperControl& operator=(const GripperControl&) = delete;

    [[nodiscard]] bool holdMode() const { return static_cast<bool>(reader_); }
    [[nodiscard]] bool closed() const { return commanded_closed_; }
    [[nodiscard]] bool failed() const { return failed_; }
    [[nodiscard]] std::string name() const { return gripper_->name(); }
    void toggle() { toggled_closed_ = !toggled_closed_; }
    // Last error from the gripper thread, cleared on read.
    std::optional<std::string> takeError();

private:
    void loop();

    std::unique_ptr<Gripper> gripper_;
    KeyStateReader reader_;
    int poll_ms_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> toggled_closed_{false};
    std::atomic<bool> commanded_closed_{false};
    std::atomic<bool> failed_{false};
    std::mutex error_mutex_;
    std::optional<std::string> error_;
    std::thread thread_;
};

// X11 reader for the Space key (works while any key combo is held, and during
// arm motion). Returns an empty reader if there is no X display or the tool
// was built without X11.
KeyStateReader makeX11SpaceReader();

}  // namespace sac
