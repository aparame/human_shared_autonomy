#include "sac/gripper.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>

#ifdef SAC_HAVE_X11
#include <X11/Xlib.h>
#include <X11/keysym.h>
#endif

namespace sac {

// ---------------------------------------------------------------------------
// Modbus RTU
// ---------------------------------------------------------------------------
std::uint16_t modbusCrc16(const std::vector<std::uint8_t>& data) {
    std::uint16_t crc = 0xFFFF;
    for (std::uint8_t byte : data) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i) crc = (crc & 1U) ? static_cast<std::uint16_t>((crc >> 1) ^ 0xA001) : crc >> 1;
    }
    return crc;
}

std::vector<std::uint8_t> modbusWriteRegisters(std::uint8_t slave, std::uint16_t start,
                                               const std::vector<std::uint16_t>& values) {
    const auto n = static_cast<std::uint16_t>(values.size());
    std::vector<std::uint8_t> f{slave, 0x10,
                                static_cast<std::uint8_t>(start >> 8), static_cast<std::uint8_t>(start & 0xFF),
                                static_cast<std::uint8_t>(n >> 8), static_cast<std::uint8_t>(n & 0xFF),
                                static_cast<std::uint8_t>(n * 2)};
    for (std::uint16_t v : values) {
        f.push_back(static_cast<std::uint8_t>(v >> 8));
        f.push_back(static_cast<std::uint8_t>(v & 0xFF));
    }
    const std::uint16_t crc = modbusCrc16(f);
    f.push_back(static_cast<std::uint8_t>(crc & 0xFF));
    f.push_back(static_cast<std::uint8_t>(crc >> 8));
    return f;
}

std::vector<std::uint8_t> modbusReadInputRegisters(std::uint8_t slave, std::uint16_t start, std::uint16_t count) {
    std::vector<std::uint8_t> f{slave, 0x04, static_cast<std::uint8_t>(start >> 8), static_cast<std::uint8_t>(start & 0xFF),
                                static_cast<std::uint8_t>(count >> 8), static_cast<std::uint8_t>(count & 0xFF)};
    const std::uint16_t crc = modbusCrc16(f);
    f.push_back(static_cast<std::uint8_t>(crc & 0xFF));
    f.push_back(static_cast<std::uint8_t>(crc >> 8));
    return f;
}

RobotiqStatus parseRobotiqStatus(const std::vector<std::uint8_t>& b) {
    if (b.size() < 6) throw std::invalid_argument("Robotiq status needs 6 bytes");
    RobotiqStatus s;
    s.activated = b[0] & 0x01;
    s.go = (b[0] >> 3) & 0x01;
    s.activation = (b[0] >> 4) & 0x03;
    s.object = (b[0] >> 6) & 0x03;
    s.fault = b[2] & 0x0F;
    s.position_request = b[3];
    s.position = b[4];
    s.current = b[5];
    return s;
}

// ---------------------------------------------------------------------------
// Robotiq 2F over RS-485
// ---------------------------------------------------------------------------
namespace {
constexpr std::uint16_t kCommandRegister = 0x03E8;

speed_t toBaud(int baud) {
    switch (baud) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        default: throw std::invalid_argument("Unsupported gripper baud rate " + std::to_string(baud));
    }
}
}  // namespace

RobotiqSerialGripper::RobotiqSerialGripper(RobotiqSerialConfig cfg) : cfg_(std::move(cfg)) {
    fd_ = ::open(cfg_.port.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd_ < 0) throw std::runtime_error("Cannot open gripper port " + cfg_.port + ": " + std::strerror(errno));
    termios t{};
    if (tcgetattr(fd_, &t) != 0) {
        ::close(fd_);
        throw std::runtime_error("Not a serial port: " + cfg_.port);
    }
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= static_cast<tcflag_t>(~(CSTOPB | PARENB | CRTSCTS));
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, toBaud(cfg_.baudrate));
    cfsetospeed(&t, toBaud(cfg_.baudrate));
    tcsetattr(fd_, TCSANOW, &t);
    tcflush(fd_, TCIOFLUSH);

    // Activation: clear rACT, then set rACT (same sequence as the LeRobot driver).
    writeRegisters(kCommandRegister, {0x0000, 0x0000, 0x0000});
    usleep(50'000);
    writeRegisters(kCommandRegister, {0x0100, 0x0000, 0x0000});
    usleep(200'000);
}

RobotiqSerialGripper::~RobotiqSerialGripper() {
    if (fd_ >= 0) ::close(fd_);
}

void RobotiqSerialGripper::setClosed(bool closed) {
    const std::uint8_t pos = closed ? cfg_.closed_position : cfg_.open_position;
    // 0x0900 = rACT | rGTO; then position; then speed << 8 | force.
    writeRegisters(kCommandRegister,
                   {0x0900, pos, static_cast<std::uint16_t>((cfg_.speed << 8) | cfg_.force)});
}

void RobotiqSerialGripper::command(std::uint8_t position, std::uint8_t speed, std::uint8_t force) {
    writeRegisters(kCommandRegister, {0x0900, position, static_cast<std::uint16_t>((speed << 8) | force)});
}

std::vector<std::uint8_t> RobotiqSerialGripper::readReply(std::size_t expected, int timeout_ms) {
    std::vector<std::uint8_t> reply(expected);
    std::size_t got = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (got < expected && std::chrono::steady_clock::now() < deadline) {
        pollfd p{fd_, POLLIN, 0};
        if (poll(&p, 1, 5) > 0) {
            const ssize_t n = ::read(fd_, reply.data() + got, expected - got);
            if (n > 0) got += static_cast<std::size_t>(n);
            if (got >= 2 && (reply[1] & 0x80) && got >= 5) break;  // exception reply is 5 bytes
        }
    }
    reply.resize(got);
    return reply;
}

RobotiqStatus RobotiqSerialGripper::status() {
    const auto frame = modbusReadInputRegisters(cfg_.slave_id, 0x07D0, 3);
    tcflush(fd_, TCIFLUSH);
    if (::write(fd_, frame.data(), frame.size()) != static_cast<ssize_t>(frame.size())) {
        throw std::runtime_error("Gripper write failed: " + std::string(std::strerror(errno)));
    }
    // slave, 0x04, byte count (6), 6 data bytes, CRC (2) = 11 bytes
    const auto r = readReply(11, 100);
    if (r.size() >= 3 && (r[1] & 0x80)) throw std::runtime_error("Gripper status: Modbus exception " + std::to_string(r[2]));
    if (r.size() != 11 || r[1] != 0x04 || r[2] != 6) throw std::runtime_error("Gripper status: no / short reply");
    const std::vector<std::uint8_t> body(r.begin(), r.end() - 2);
    const std::uint16_t crc = modbusCrc16(body);
    if (r[9] != (crc & 0xFF) || r[10] != (crc >> 8)) throw std::runtime_error("Gripper status: CRC mismatch");
    return parseRobotiqStatus({r.begin() + 3, r.begin() + 9});
}

void RobotiqSerialGripper::writeRegisters(std::uint16_t start, const std::vector<std::uint16_t>& values) {
    const auto frame = modbusWriteRegisters(cfg_.slave_id, start, values);
    tcflush(fd_, TCIFLUSH);
    if (::write(fd_, frame.data(), frame.size()) != static_cast<ssize_t>(frame.size())) {
        throw std::runtime_error("Gripper write failed: " + std::string(std::strerror(errno)));
    }
    // Normal reply is 8 bytes. A missing reply is tolerated (as in LeRobot);
    // an exception reply is an error.
    std::uint8_t reply[8];
    std::size_t got = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (got < sizeof reply && std::chrono::steady_clock::now() < deadline) {
        pollfd p{fd_, POLLIN, 0};
        if (poll(&p, 1, 10) > 0) {
            const ssize_t n = ::read(fd_, reply + got, sizeof reply - got);
            if (n > 0) got += static_cast<std::size_t>(n);
        }
    }
    if (got >= 2 && (reply[1] & 0x80)) {
        throw std::runtime_error("Gripper returned Modbus exception code " + std::to_string(got >= 3 ? reply[2] : 0));
    }
}

// ---------------------------------------------------------------------------
// Background control
// ---------------------------------------------------------------------------
GripperControl::GripperControl(std::unique_ptr<Gripper> gripper, KeyStateReader held_reader, int poll_ms)
    : gripper_(std::move(gripper)), reader_(std::move(held_reader)), poll_ms_(poll_ms) {
    thread_ = std::thread([this] { loop(); });
}

GripperControl::~GripperControl() {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
}

std::optional<std::string> GripperControl::takeError() {
    std::lock_guard<std::mutex> lock(error_mutex_);
    auto e = std::move(error_);
    error_.reset();
    return e;
}

void GripperControl::loop() {
    bool first = true;
    bool desired = false;
    while (!stop_) {
        if (reader_) {
            if (const auto held = reader_()) desired = *held;  // unreadable -> keep last state
        } else {
            desired = toggled_closed_;
        }
        if (!failed_ && (first || desired != commanded_closed_)) {
            try {
                gripper_->setClosed(desired);
                commanded_closed_ = desired;
                first = false;
            } catch (const std::exception& e) {
                failed_ = true;
                std::lock_guard<std::mutex> lock(error_mutex_);
                error_ = e.what();
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(poll_ms_));
    }
}

// ---------------------------------------------------------------------------
// X11 Space key reader
// ---------------------------------------------------------------------------
KeyStateReader makeX11SpaceReader() {
#ifdef SAC_HAVE_X11
    Display* dpy = XOpenDisplay(nullptr);
    if (dpy == nullptr) return {};
    const KeyCode code = XKeysymToKeycode(dpy, XK_space);
    if (code == 0) {
        XCloseDisplay(dpy);
        return {};
    }
    // The display connection lives as long as the reader (used by one thread only).
    std::shared_ptr<Display> owner(dpy, [](Display* d) { XCloseDisplay(d); });
    return [owner, code]() -> std::optional<bool> {
        char keys[32];
        if (XQueryKeymap(owner.get(), keys) == 0) return std::nullopt;
        return (keys[code / 8] & (1 << (code % 8))) != 0;
    };
#else
    return {};
#endif
}

}  // namespace sac
