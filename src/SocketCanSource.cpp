// SocketCAN reader for the "can_live" replay source (Linux only).
// A thread reads the interface and delivers each frame, stamped with wall-clock
// and steady-clock receive times, into the adapter's bounded inbox (overflow is
// counted and reported by the adapter, never hidden).
#if defined(__linux__)

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>

#include "vsecsim/replay/SourceAdapters.hpp"

namespace vsecsim::replay {

namespace {

class SocketCanReader {
public:
    SocketCanReader(const std::string& channel, std::shared_ptr<LiveCanAdapter::Inbox> inbox)
        : inbox_(std::move(inbox)) {
        if (channel.empty() || channel.size() >= IFNAMSIZ)
            throw SourceError("invalid SocketCAN interface name '" + channel + "'");
        fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd_ < 0) throw SourceError(std::string("socket(PF_CAN) failed: ") + std::strerror(errno));
        struct ifreq ifr;
        std::memset(&ifr, 0, sizeof ifr);
        std::strncpy(ifr.ifr_name, channel.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
            std::string err = std::strerror(errno);
            ::close(fd_);
            throw SourceError("SocketCAN interface '" + channel + "' not found: " + err);
        }
        int on = 1;
        ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof on);  // accept FD frames when present
        struct sockaddr_can addr;
        std::memset(&addr, 0, sizeof addr);
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (::bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof addr) < 0) {
            std::string err = std::strerror(errno);
            ::close(fd_);
            throw SourceError("bind to '" + channel + "' failed: " + err);
        }
        run_ = true;
        thread_ = std::thread([this] { loop(); });
    }

    ~SocketCanReader() {
        run_ = false;
        if (thread_.joinable()) thread_.join();
        if (fd_ >= 0) ::close(fd_);
    }

private:
    void loop() {
        using namespace std::chrono;
        while (run_) {
            struct pollfd p{fd_, POLLIN, 0};
            if (::poll(&p, 1, 50) <= 0) continue;
            canfd_frame buf;
            ssize_t n = ::read(fd_, &buf, sizeof buf);
            if (n != CAN_MTU && n != CANFD_MTU) continue;
            if (buf.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) continue;
            const TimeNs steady = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
            const TimeNs wall = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
            CanFrame f;
            f.extended = (buf.can_id & CAN_EFF_FLAG) != 0;
            f.id = buf.can_id & (f.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
            f.fd = n == CANFD_MTU;
            f.bitrateSwitch = f.fd && (buf.flags & CANFD_BRS);
            f.len = buf.len > 64 ? 64 : buf.len;
            std::memcpy(f.data.data(), buf.data, f.len);
            inbox_->deliver(f, wall, steady);
        }
    }

    std::shared_ptr<LiveCanAdapter::Inbox> inbox_;
    int fd_ = -1;
    std::atomic<bool> run_{false};
    std::thread thread_;
};

}  // namespace

std::shared_ptr<void> startSocketCanReader(const std::string& channel, std::shared_ptr<LiveCanAdapter::Inbox> inbox) {
    return std::make_shared<SocketCanReader>(channel, std::move(inbox));
}

}  // namespace vsecsim::replay

#endif  // __linux__
