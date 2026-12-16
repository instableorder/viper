// Recordings and replay (DR-08).
//
// A recording is an initial snapshot, every command applied after it, the
// state hash at every whole sim second, and a keyframe snapshot every 30 s of
// sim time for seeking. Replaying feeds the same commands into a fresh world
// built by the same setup code and checks every hash on the way, so a replay
// either reproduces the run bit for bit or reports the first second where it
// diverged.
//
// File layout: magic "VIPRRECD", u32 version, then u64-length-prefixed
// sections: meta (platform tag, end tick), initial snapshot, commands,
// hashes, keyframes; then a u64 FNV-1a of everything before it.
#pragma once

#include <viper/sim/command.hpp>
#include <viper/sim/world.hpp>

#include <cstdint>
#include <filesystem>
#include <functional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace viper::sim {

inline constexpr Tick kDefaultKeyframeInterval = 30ULL * kBaseRateHz;

struct Recording {
    struct Keyframe {
        Tick tick = 0;
        std::vector<std::uint8_t> snapshot;
    };

    std::string platform;  // build platform tag; replays are same-platform (DR-02)
    Tick start_tick = 0;
    Tick end_tick = 0;
    std::vector<std::uint8_t> initial;
    std::vector<Command> commands;                       // in application order
    std::vector<std::pair<Tick, std::uint64_t>> hashes;  // every whole second
    std::vector<Keyframe> keyframes;
};

// Records a running world from now on. Installs the world's command and hash
// observers until finish() or destruction.
class Recorder {
public:
    explicit Recorder(World& world, std::string platform,
                      Tick keyframe_interval = kDefaultKeyframeInterval);
    Recorder(const Recorder&) = delete;
    Recorder& operator=(const Recorder&) = delete;
    Recorder(Recorder&&) = delete;
    Recorder& operator=(Recorder&&) = delete;
    ~Recorder();

    [[nodiscard]] bool active() const noexcept { return active_; }
    [[nodiscard]] const Recording& recording() const noexcept { return rec_; }

    // Stop recording and return it.
    Recording finish();

private:
    void detach();

    World& world_;
    Recording rec_;
    Tick keyframe_interval_;
    bool active_ = true;
};

[[nodiscard]] std::vector<std::uint8_t> save_recording(const Recording& rec);
[[nodiscard]] bool load_recording(std::span<const std::uint8_t> bytes, Recording& out,
                                  std::string& error);
bool save_recording_file(const Recording& rec, const std::filesystem::path& path);
[[nodiscard]] bool load_recording_file(const std::filesystem::path& path, Recording& out,
                                       std::string& error);

struct ReplayResult {
    bool ok = false;
    std::string error;
    Tick start_tick = 0;  // where the replay actually started (keyframe)
    Tick end_tick = 0;
    std::uint64_t final_hash = 0;
    std::size_t hashes_checked = 0;
};

// Replay `rec` into `world`, which must be freshly set up by the same setup
// code. With from > start, starts at the latest keyframe at or before `from`
// (seeking). Runs to rec.end_tick and compares every recorded hash.
// after_tick, if given, sees the world after every tick (exports; it must
// not change the world). With keep_going the replay does not stop at the
// first hash mismatch: the recorded commands are fed to the end (to see how
// a changed sim answers the same inputs); the result still reports the
// first mismatch and is not ok.
[[nodiscard]] ReplayResult replay(World& world, const Recording& rec, Tick from = 0,
                                  const std::function<void(const World&)>& after_tick = {},
                                  bool keep_going = false);

}  // namespace viper::sim
