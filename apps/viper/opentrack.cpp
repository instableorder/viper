#include "opentrack.hpp"

#include <viper/core/log.hpp>

#include <cstring>
#include <type_traits>

#if defined(_WIN32)
#include <winsock2.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace viper::app {

OpenTrackReceiver::OpenTrackReceiver(std::uint16_t port) {
#if defined(_WIN32)
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        VIPER_LOG_ERROR("input", "OpenTrack: WSAStartup failed");
        return;
    }
    const SOCKET s = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) {
        VIPER_LOG_ERROR("input", "OpenTrack: cannot create a UDP socket");
        return;
    }
    u_long nonblocking = 1;
    ioctlsocket(s, FIONBIO, &nonblocking);
#else
    const int s = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) {
        VIPER_LOG_ERROR("input", "OpenTrack: cannot create a UDP socket");
        return;
    }
    fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK);
#endif
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        VIPER_LOG_ERROR("input", "OpenTrack: cannot listen on UDP port {}", port);
#if defined(_WIN32)
        closesocket(s);
#else
        ::close(s);
#endif
        return;
    }
    socket_ = static_cast<std::int64_t>(s);
    VIPER_LOG_INFO("input", "OpenTrack: listening on 127.0.0.1:{} (UDP)", port);
}

OpenTrackReceiver::~OpenTrackReceiver() {
    if (socket_ < 0) {
        return;
    }
#if defined(_WIN32)
    closesocket(static_cast<SOCKET>(socket_));
    WSACleanup();
#else
    ::close(static_cast<int>(socket_));
#endif
}

bool OpenTrackReceiver::poll(HeadPose& pose) {
    if (socket_ < 0) {
        return false;
    }
    bool got = false;
    for (;;) {
        double v[6]{};
#if defined(_WIN32)
        const int n = ::recv(static_cast<SOCKET>(socket_), reinterpret_cast<char*>(v),
                             static_cast<int>(sizeof(v)), 0);
#else
        const auto n = ::recv(static_cast<int>(socket_), v, sizeof(v), 0);
#endif
        if (n != static_cast<std::remove_const_t<decltype(n)>>(sizeof(v))) {
            break;  // nothing waiting (or a malformed datagram)
        }
        pose = {v[0], v[1], v[2], v[3], v[4], v[5]};
        got = true;
        ++packets_;
    }
    return got;
}

}  // namespace viper::app
