#include <viper/core/binary_io.hpp>
#include <viper/core/hash.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>

#include <algorithm>
#include <cstring>
#include <format>
#include <string_view>

namespace viper::sim {

namespace {

constexpr std::string_view kMagic = "VIPRRECD";
constexpr std::uint32_t kVersion = 1;

std::uint64_t fnv(std::span<const std::uint8_t> bytes) {
    core::StateHasher h;
    for (const std::uint8_t b : bytes) {
        h.add_byte(b);
    }
    return h.value();
}

void put_blob(core::ByteWriter& w, std::span<const std::uint8_t> blob) {
    w.put(static_cast<std::uint64_t>(blob.size()));
    w.put_bytes(blob);
}

std::span<const std::uint8_t> get_blob(core::ByteReader& r) {
    const auto n = r.get<std::uint64_t>();
    if (n > r.remaining()) {
        r.fail();
        return {};
    }
    return r.get_bytes(static_cast<std::size_t>(n));
}

}  // namespace

Recorder::Recorder(World& world, std::string platform, Tick keyframe_interval)
    : world_(world), keyframe_interval_(keyframe_interval) {
    rec_.platform = std::move(platform);
    rec_.start_tick = world.tick();
    rec_.initial = save_snapshot(world);
    world_.set_command_observer([this](const Command& c) { rec_.commands.push_back(c); });
    world_.set_hash_observer([this](Tick t, std::uint64_t h) {
        rec_.hashes.emplace_back(t, h);
        if (keyframe_interval_ != 0 && t % keyframe_interval_ == 0) {
            rec_.keyframes.push_back({t, save_snapshot(world_)});
        }
    });
}

Recorder::~Recorder() {
    detach();
}

void Recorder::detach() {
    if (active_) {
        world_.set_command_observer({});
        world_.set_hash_observer({});
        active_ = false;
    }
}

Recording Recorder::finish() {
    detach();
    rec_.end_tick = world_.tick();
    return std::move(rec_);
}

std::vector<std::uint8_t> save_recording(const Recording& rec) {
    core::ByteWriter w;
    for (const char c : kMagic) {
        w.put(static_cast<std::uint8_t>(c));
    }
    w.put(kVersion);

    core::ByteWriter meta;
    meta.put_string(rec.platform);
    meta.put(rec.start_tick);
    meta.put(rec.end_tick);
    put_blob(w, meta.bytes());

    put_blob(w, rec.initial);

    core::ByteWriter cmds;
    cmds.put(static_cast<std::uint64_t>(rec.commands.size()));
    for (const Command& c : rec.commands) {
        write_command(cmds, c);
    }
    put_blob(w, cmds.bytes());

    core::ByteWriter hashes;
    hashes.put(static_cast<std::uint64_t>(rec.hashes.size()));
    for (const auto& [t, h] : rec.hashes) {
        hashes.put(t);
        hashes.put(h);
    }
    put_blob(w, hashes.bytes());

    w.put(static_cast<std::uint64_t>(rec.keyframes.size()));
    for (const Recording::Keyframe& k : rec.keyframes) {
        w.put(k.tick);
        put_blob(w, k.snapshot);
    }

    auto bytes = w.take();
    core::ByteWriter trailer;
    trailer.put(fnv(bytes));
    bytes.insert(bytes.end(), trailer.bytes().begin(), trailer.bytes().end());
    return bytes;
}

bool load_recording(std::span<const std::uint8_t> bytes, Recording& out, std::string& error) {
    if (bytes.size() < kMagic.size() + 12U ||
        std::memcmp(bytes.data(), kMagic.data(), kMagic.size()) != 0) {
        error = "not a Viper recording (bad magic)";
        return false;
    }
    if (core::ByteReader{bytes.subspan(bytes.size() - 8U)}.get<std::uint64_t>() !=
        fnv(bytes.first(bytes.size() - 8U))) {
        error = "recording is corrupt (integrity hash mismatch)";
        return false;
    }
    core::ByteReader r{bytes.first(bytes.size() - 8U)};
    (void)r.get_bytes(kMagic.size());
    if (const auto v = r.get<std::uint32_t>(); v != kVersion) {
        error = std::format("recording version {} is not supported", v);
        return false;
    }
    Recording rec;
    {
        core::ByteReader m{get_blob(r)};
        rec.platform = m.get_string(256);
        rec.start_tick = m.get<std::uint64_t>();
        rec.end_tick = m.get<std::uint64_t>();
        if (!m.ok()) {
            r.fail();
        }
    }
    {
        const auto s = get_blob(r);
        rec.initial.assign(s.begin(), s.end());
    }
    {
        core::ByteReader c{get_blob(r)};
        const auto n = c.get<std::uint64_t>();
        for (std::uint64_t i = 0; i < n && c.ok(); ++i) {
            rec.commands.push_back(read_command(c));
        }
        if (!c.ok()) {
            r.fail();
        }
    }
    {
        core::ByteReader h{get_blob(r)};
        const auto n = h.get<std::uint64_t>();
        for (std::uint64_t i = 0; i < n && h.ok(); ++i) {
            const auto t = h.get<std::uint64_t>();
            const auto v = h.get<std::uint64_t>();
            rec.hashes.emplace_back(t, v);
        }
        if (!h.ok()) {
            r.fail();
        }
    }
    const auto keyframes = r.get<std::uint64_t>();
    for (std::uint64_t i = 0; i < keyframes && r.ok(); ++i) {
        Recording::Keyframe k;
        k.tick = r.get<std::uint64_t>();
        const auto s = get_blob(r);
        k.snapshot.assign(s.begin(), s.end());
        rec.keyframes.push_back(std::move(k));
    }
    if (!r.ok() || !r.at_end()) {
        error = "recording is truncated or malformed";
        return false;
    }
    out = std::move(rec);
    return true;
}

bool save_recording_file(const Recording& rec, const std::filesystem::path& path) {
    return core::write_file(path, save_recording(rec));
}

bool load_recording_file(const std::filesystem::path& path, Recording& out, std::string& error) {
    std::vector<std::uint8_t> bytes;
    if (!core::read_file(path, bytes)) {
        error = std::format("cannot read {}", path.string());
        return false;
    }
    return load_recording(bytes, out, error);
}

ReplayResult replay(World& world, const Recording& rec, Tick from,
                    const std::function<void(const World&)>& after_tick, bool keep_going) {
    ReplayResult result;

    // Pick the starting snapshot: the latest keyframe at or before `from`.
    std::span<const std::uint8_t> start = rec.initial;
    for (const Recording::Keyframe& k : rec.keyframes) {
        if (k.tick <= from && k.tick <= rec.end_tick) {
            start = k.snapshot;
        }
    }
    const LoadResult loaded = load_snapshot(world, start);
    if (!loaded.ok) {
        result.error = "cannot load the starting snapshot: " + loaded.error;
        return result;
    }
    result.start_tick = world.tick();

    // The recording holds every command applied after its start, so the
    // commands pending in the snapshot are replaced by the recorded ones.
    world.mutable_queue().clear();
    for (const Command& c : rec.commands) {
        if (c.tick >= result.start_tick && !world.submit(c)) {
            result.error =
                std::format("recorded command type {} at tick {} was rejected", c.type, c.tick);
            return result;
        }
    }

    auto expected = std::lower_bound(
        rec.hashes.begin(), rec.hashes.end(), result.start_tick + 1,
        [](const std::pair<Tick, std::uint64_t>& p, Tick t) { return p.first < t; });
    std::string mismatch;
    world.set_hash_observer([&](Tick t, std::uint64_t h) {
        while (expected != rec.hashes.end() && expected->first < t) {
            ++expected;
        }
        if (expected != rec.hashes.end() && expected->first == t) {
            ++result.hashes_checked;
            if (expected->second != h && mismatch.empty()) {
                mismatch =
                    std::format("diverged at tick {} (sim second {}): {:016x}, recorded {:016x}", t,
                                t / kBaseRateHz, h, expected->second);
            }
        }
    });
    while (world.tick() < rec.end_tick && (keep_going || mismatch.empty())) {
        world.step();
        if (after_tick) {
            after_tick(world);
        }
    }
    world.set_hash_observer({});

    result.end_tick = world.tick();
    result.final_hash = world.state_hash();
    if (!mismatch.empty()) {
        result.error = mismatch;
        return result;
    }
    result.ok = true;
    return result;
}

}  // namespace viper::sim
