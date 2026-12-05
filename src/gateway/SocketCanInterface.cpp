// Linux SocketCAN gateway interface (receive + transmit). Linux only.
#if defined(__linux__)

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstring>
#include <thread>

#include "vsecsim/gateway/NetworkInterface.hpp"

namespace vsecsim::gateway {

namespace {

class SocketCanInterface : public InterfaceBase {
public:
    using InterfaceBase::InterfaceBase;
    ~SocketCanInterface() override { close(); }

    void open(RxHandler onReceive) override {
        if (s_.channel.empty() || s_.channel.size() >= IFNAMSIZ)
            throw InterfaceError("interface '" + s_.id + "': invalid SocketCAN channel '" + s_.channel + "'");
        fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd_ < 0) throw InterfaceError(std::string("socket(PF_CAN) failed: ") + std::strerror(errno));
        struct ifreq ifr;
        std::memset(&ifr, 0, sizeof ifr);
        std::strncpy(ifr.ifr_name, s_.channel.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) fail("SocketCAN interface '" + s_.channel + "' not found");
        const int ifindex = ifr.ifr_ifindex;
        if (s_.network == NetworkType::CanFd) {
            if (::ioctl(fd_, SIOCGIFMTU, &ifr) < 0 || ifr.ifr_mtu != CANFD_MTU)
                fail("interface '" + s_.channel + "' does not support CAN FD");
            int on = 1;
            if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof on) < 0) fail("enable CAN FD frames");
        }
        int flags = ::fcntl(fd_, F_GETFL, 0);
        ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
        struct sockaddr_can addr;
        std::memset(&addr, 0, sizeof addr);
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifindex;
        if (::bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof addr) < 0) fail("bind");
        openCapture();
        running_ = true;
        rx_ = std::thread([this, onReceive] { rxLoop(onReceive); });
    }

    void close() override {
        running_ = false;
        if (rx_.joinable()) rx_.join();
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        closeCapture();
    }

    TxResult transmit(const GatewayMessage& m) override {
        TxResult r;
        if (fd_ < 0) return {TxStatus::Error, "interface not open", 0};
        if (m.fd && s_.network != NetworkType::CanFd) return {TxStatus::Error, "CAN FD frame on classic CAN", 0};
        if (!reserveAirtime(m, r)) return r;
        canfd_frame buf;
        std::memset(&buf, 0, sizeof buf);
        buf.can_id = m.id | (m.extended ? CAN_EFF_FLAG : 0u);
        buf.len = static_cast<__u8>(m.payload.size());
        if (m.fd && m.bitrateSwitch) buf.flags |= CANFD_BRS;
        std::memcpy(buf.data, m.payload.data(), m.payload.size());
        const std::size_t size = m.fd ? CANFD_MTU : CAN_MTU;
        ssize_t n = ::write(fd_, &buf, size);
        if (n == static_cast<ssize_t>(size)) {
            capture(m);
            return r;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS))
            return {TxStatus::Busy, "kernel transmit queue full", steadyNowNs() + 200 * kNsPerUs};
        return {TxStatus::Error, std::string("write failed: ") + std::strerror(errno), 0};
    }

private:
    [[noreturn]] void fail(const std::string& what) {
        std::string err = what + ": " + std::strerror(errno);
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
        throw InterfaceError("interface '" + s_.id + "': " + err);
    }

    void rxLoop(const RxHandler& onReceive) {
        while (running_) {
            struct pollfd p{fd_, POLLIN, 0};
            if (::poll(&p, 1, 50) <= 0) continue;
            canfd_frame buf;
            ssize_t n = ::read(fd_, &buf, sizeof buf);
            if (n != CAN_MTU && n != CANFD_MTU) continue;
            if (buf.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) continue;
            GatewayMessage m;
            m.sourceInterface = s_.id;
            m.network = s_.network;
            m.extended = (buf.can_id & CAN_EFF_FLAG) != 0;
            m.id = buf.can_id & (m.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
            m.fd = n == CANFD_MTU;
            m.bitrateSwitch = m.fd && (buf.flags & CANFD_BRS);
            m.payload.assign(buf.data, buf.data + buf.len);
            m.rxTime = steadyNowNs();
            capture(m);
            onReceive(std::move(m));
        }
    }

    int fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread rx_;
};

}  // namespace

InterfaceBinding makeSocketCanBinding() {
    InterfaceBinding b;
    b.description = "Linux SocketCAN (vcan0, can0, ...)";
    b.networks = {NetworkType::Can, NetworkType::CanFd};
    b.isVirtual = false;
    b.validate = [](const InterfaceSettings& s, const std::string& field, std::vector<ConfigIssue>& issues) {
        if (s.channel.size() >= IFNAMSIZ) issues.push_back({field + ".channel", "interface name too long"});
        if (s.channel.rfind("vcan", 0) != 0 && !s.allowPhysical)
            issues.push_back({field + ".channel", "'" + s.channel +
                                                      "' is not a vcan interface; set allow_physical=true to attach "
                                                      "the gateway to a physical bus (SRS NFR-9)"});
        if (!s.options.isNull() && !(s.options.isObject() && s.options.asObject().empty()))
            issues.push_back({field + ".options", "socketcan binding takes no options"});
    };
    b.create = [](const InterfaceSettings& s) { return std::unique_ptr<INetworkInterface>(new SocketCanInterface(s)); };
    return b;
}

}  // namespace vsecsim::gateway

#endif  // __linux__
