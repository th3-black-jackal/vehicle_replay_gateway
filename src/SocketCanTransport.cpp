// Linux SocketCAN backend (SRS IF-3). Compiled only on Linux.
#if defined(__linux__)

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

#include "vsecsim/replay/CanTransport.hpp"

namespace vsecsim::replay {

namespace {

class SocketCanTransport : public ICanTransport {
public:
    ~SocketCanTransport() override { close(); }
    std::string name() const override { return "socketcan"; }

    void open(const OutputSettings& s) override {
        if (s.channel.empty() || s.channel.size() >= IFNAMSIZ)
            throw TransportError("invalid SocketCAN interface name '" + s.channel + "'");
        fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd_ < 0) throw TransportError(std::string("socket(PF_CAN) failed: ") + std::strerror(errno));

        struct ifreq ifr;
        std::memset(&ifr, 0, sizeof ifr);
        std::strncpy(ifr.ifr_name, s.channel.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
            std::string err = std::strerror(errno);
            close();
            throw TransportError("SocketCAN interface '" + s.channel + "' not found: " + err);
        }
        int ifindex = ifr.ifr_ifindex;

        fdMode_ = s.mode == CanMode::Fd;
        if (fdMode_) {
            // CAN-RA-CFG-08: reject CAN FD when the interface cannot carry it.
            if (::ioctl(fd_, SIOCGIFMTU, &ifr) < 0 || ifr.ifr_mtu != CANFD_MTU) {
                close();
                throw TransportError("interface '" + s.channel + "' does not support CAN FD (MTU != CANFD_MTU)");
            }
            int on = 1;
            if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof on) < 0) {
                std::string err = std::strerror(errno);
                close();
                throw TransportError("enabling CAN FD frames failed: " + err);
            }
        }
        // Do not receive our own traffic.
        int off = 0;
        ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &off, sizeof off);

        int flags = ::fcntl(fd_, F_GETFL, 0);
        ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);

        struct sockaddr_can addr;
        std::memset(&addr, 0, sizeof addr);
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifindex;
        if (::bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof addr) < 0) {
            std::string err = std::strerror(errno);
            close();
            throw TransportError("bind to '" + s.channel + "' failed: " + err);
        }
    }

    void close() override {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    SendResult send(const CanFrame& f, std::chrono::nanoseconds timeout) override {
        if (fd_ < 0) return {SendStatus::Error, "transport not open"};
        if (f.fd && !fdMode_) return {SendStatus::Error, "CAN FD frame on classic CAN socket"};

        canfd_frame buf;
        std::memset(&buf, 0, sizeof buf);
        buf.can_id = f.id | (f.extended ? CAN_EFF_FLAG : 0u);
        buf.len = f.len;
        if (f.fd && f.bitrateSwitch) buf.flags |= CANFD_BRS;
        std::memcpy(buf.data, f.data.data(), f.len);
        const std::size_t size = f.fd ? CANFD_MTU : CAN_MTU;

        auto deadline = std::chrono::steady_clock::now() + timeout;
        while (true) {
            ssize_t n = ::write(fd_, &buf, size);
            if (n == static_cast<ssize_t>(size)) return {};
            if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != ENOBUFS && errno != EINTR)
                return {SendStatus::Error, std::string("write failed: ") + std::strerror(errno)};
            auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline -
                                                                                   std::chrono::steady_clock::now());
            if (remaining.count() <= 0) return {SendStatus::Timeout, "transmit queue full until send timeout"};
            struct pollfd p{fd_, POLLOUT, 0};
            ::poll(&p, 1, static_cast<int>(std::min<long long>(remaining.count(), 10)));
        }
    }

private:
    int fd_ = -1;
    bool fdMode_ = false;
};

}  // namespace

TransportType makeSocketCanTransportType() {
    TransportType t;
    t.description = "Linux SocketCAN (can0, vcan0, ...)";
    t.capabilities.canFd = true;
    t.capabilities.isVirtual = false;
    t.validate = [](const OutputSettings& s, std::vector<ConfigIssue>& issues) {
        if (s.channel.size() >= IFNAMSIZ)
            issues.push_back({"output.channel", "interface name longer than IFNAMSIZ-1"});
        // SRS NFR-9: confine replay to virtual interfaces unless explicitly allowed.
        if (s.channel.rfind("vcan", 0) != 0 && !s.allowPhysical)
            issues.push_back({"output.channel", "'" + s.channel +
                                                    "' is not a vcan interface; set output.allow_physical=true to "
                                                    "transmit on a physical bus"});
        if (!s.options.isNull() && !(s.options.isObject() && s.options.asObject().empty()))
            issues.push_back({"output.options", "socketcan transport takes no options"});
    };
    t.create = [] { return std::unique_ptr<ICanTransport>(new SocketCanTransport()); };
    return t;
}

}  // namespace vsecsim::replay

#endif  // __linux__
