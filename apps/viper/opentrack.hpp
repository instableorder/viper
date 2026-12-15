// Head tracking from OpenTrack's "UDP over network" output: datagrams of six
// little-endian doubles, x, y, z (cm) and yaw, pitch, roll (deg), sent to a
// local port (4242 by default). Polled once per frame; the newest pose wins.
#pragma once

#include <cstdint>

namespace viper::app {

struct HeadPose {
    double x_cm = 0.0, y_cm = 0.0, z_cm = 0.0;  // OpenTrack: x right, y up, z back
    double yaw_deg = 0.0, pitch_deg = 0.0, roll_deg = 0.0;
};

class OpenTrackReceiver {
public:
    explicit OpenTrackReceiver(std::uint16_t port);
    OpenTrackReceiver(const OpenTrackReceiver&) = delete;
    OpenTrackReceiver& operator=(const OpenTrackReceiver&) = delete;
    OpenTrackReceiver(OpenTrackReceiver&&) = delete;
    OpenTrackReceiver& operator=(OpenTrackReceiver&&) = delete;
    ~OpenTrackReceiver();

    [[nodiscard]] bool ok() const noexcept { return socket_ >= 0; }
    // Read every waiting datagram; true if a new pose arrived.
    bool poll(HeadPose& pose);
    [[nodiscard]] std::uint64_t packets() const noexcept { return packets_; }

private:
    std::int64_t socket_ = -1;
    std::uint64_t packets_ = 0;
};

}  // namespace viper::app
