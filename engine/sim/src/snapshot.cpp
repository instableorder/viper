#include <viper/core/binary_io.hpp>
#include <viper/core/hash.hpp>
#include <viper/core/log.hpp>
#include <viper/sim/snapshot.hpp>

#include <cstring>
#include <format>
#include <string_view>

namespace viper::sim {

namespace {

constexpr std::string_view kMagic = "VIPRSNAP";

constexpr std::uint32_t kTagWorld = chunk_tag("WRLD");
constexpr std::uint32_t kTagTunables = chunk_tag("TUNE");
constexpr std::uint32_t kTagCommands = chunk_tag("CMDQ");
constexpr std::uint32_t kTagRecords = chunk_tag("RECD");
constexpr std::uint32_t kTagEntities = chunk_tag("ENTS");
constexpr std::uint32_t kTagComponent = chunk_tag("COMP");

constexpr std::uint32_t kCompressionNone = 0;

class ChunkWriter {
public:
    explicit ChunkWriter(core::ByteWriter& w) : w_(w) {}

    void begin(std::uint32_t tag, std::uint32_t version) {
        w_.put(tag);
        w_.put(version);
        w_.put(kCompressionNone);
        w_.put(std::uint32_t{0});
        size_at_ = w_.size();
        w_.put(std::uint64_t{0});
        ++count_;
    }

    void end() { w_.patch_u64(size_at_, w_.size() - size_at_ - 8U); }

    [[nodiscard]] std::uint32_t count() const noexcept { return count_; }

private:
    core::ByteWriter& w_;
    std::size_t size_at_ = 0;
    std::uint32_t count_ = 0;
};

struct Chunk {
    std::uint32_t tag = 0;
    std::uint32_t version = 0;
    std::span<const std::uint8_t> payload;
};

std::uint64_t fnv(std::span<const std::uint8_t> bytes) {
    core::StateHasher h;
    for (const std::uint8_t b : bytes) {
        h.add_byte(b);
    }
    return h.value();
}

LoadResult fail(std::string message) {
    LoadResult r;
    r.error = std::move(message);
    return r;
}

}  // namespace

std::string chunk_tag_name(std::uint32_t tag) {
    std::string s(4, '?');
    for (std::size_t i = 0; i < 4; ++i) {
        const auto c = static_cast<char>((tag >> (8U * i)) & 0xffU);
        s[i] = (c >= ' ' && c <= '~') ? c : '?';
    }
    return s;
}

std::vector<std::uint8_t> save_snapshot(const World& world) {
    core::ByteWriter w;
    for (const char c : kMagic) {
        w.put(static_cast<std::uint8_t>(c));
    }
    w.put(kSnapshotFormatVersion);
    const std::size_t count_at = w.size();
    w.put(std::uint32_t{0});  // chunk count, patched below

    ChunkWriter cw{w};

    cw.begin(kTagWorld, 1);
    w.put(world.tick());
    w.put(world.seed());
    w.put(world.registry().next_id());
    cw.end();

    cw.begin(kTagTunables, 1);
    world.tunables().write(w);
    cw.end();

    cw.begin(kTagCommands, 1);
    const auto& pending = world.pending_commands().pending();
    w.put(static_cast<std::uint64_t>(pending.size()));
    for (const Command& c : pending) {
        write_command(w, c);
    }
    cw.end();

    const Registry& reg = world.registry();
    for (std::size_t i = 0; i < reg.table_count(); ++i) {
        const TableBase& t = reg.table_at(i);
        cw.begin(kTagRecords, t.version());
        w.put_string(t.name());
        t.write(w);
        cw.end();
    }

    const Ecs& ecs = world.ecs();
    cw.begin(kTagEntities, 1);
    ecs.write_entities(w);
    cw.end();

    for (int id = 0; id < kMaxComponents; ++id) {
        const auto cid = static_cast<ComponentId>(id);
        if (ecs.is_registered(cid) && ecs.ops(cid).persistence == Persistence::Saved) {
            cw.begin(kTagComponent, ecs.ops(cid).version);
            w.put_string(ecs.ops(cid).name);
            ecs.write_component(cid, w);
            cw.end();
        }
    }

    w.put(world.state_hash());
    auto bytes = w.take();
    // Patch the chunk count, then append the integrity hash of everything before it.
    std::uint32_t n = cw.count();
    for (std::size_t i = 0; i < 4; ++i) {
        bytes[count_at + i] = static_cast<std::uint8_t>(n & 0xffU);
        n >>= 8U;
    }
    core::ByteWriter trailer;
    trailer.put(fnv(bytes));
    bytes.insert(bytes.end(), trailer.bytes().begin(), trailer.bytes().end());
    return bytes;
}

LoadResult load_snapshot(World& world, std::span<const std::uint8_t> bytes) {
    if (bytes.size() < kMagic.size() + 8U + 16U ||
        std::memcmp(bytes.data(), kMagic.data(), kMagic.size()) != 0) {
        return fail("not a Viper snapshot (bad magic)");
    }
    {
        core::ByteReader tail{bytes.subspan(bytes.size() - 8U)};
        if (tail.get<std::uint64_t>() != fnv(bytes.first(bytes.size() - 8U))) {
            return fail("snapshot is corrupt (integrity hash mismatch)");
        }
    }
    core::ByteReader r{bytes.first(bytes.size() - 16U)};
    (void)r.get_bytes(kMagic.size());
    const auto format = r.get<std::uint32_t>();
    if (format != kSnapshotFormatVersion) {
        return fail(std::format("snapshot format version {} is not supported (this build reads {})",
                                format, kSnapshotFormatVersion));
    }
    const auto chunk_count = r.get<std::uint32_t>();
    std::vector<Chunk> chunks;
    for (std::uint32_t i = 0; i < chunk_count && r.ok(); ++i) {
        Chunk c;
        c.tag = r.get<std::uint32_t>();
        c.version = r.get<std::uint32_t>();
        const auto compression = r.get<std::uint32_t>();
        (void)r.get<std::uint32_t>();
        const auto size = r.get<std::uint64_t>();
        if (compression != kCompressionNone) {
            return fail(std::format("chunk {}: compression {} is not supported",
                                    chunk_tag_name(c.tag), compression));
        }
        if (size > r.remaining()) {
            return fail(std::format("chunk {}: truncated", chunk_tag_name(c.tag)));
        }
        c.payload = r.get_bytes(static_cast<std::size_t>(size));
        chunks.push_back(c);
    }
    if (!r.ok() || chunks.size() != chunk_count) {
        return fail("snapshot is truncated");
    }
    const std::uint64_t stored_hash =
        core::ByteReader{bytes.subspan(bytes.size() - 16U, 8U)}.get<std::uint64_t>();

    LoadResult result;
    std::string error;
    bool have_world = false;
    bool have_entities = false;
    Tick tick = 0;
    std::uint64_t seed = 0;
    std::uint64_t next_persistent = 1;

    Registry& reg = world.registry();
    reg.clear();
    world.tunables().reset_all();
    world.mutable_queue().clear();
    Ecs& ecs = world.ecs();
    std::array<bool, kMaxComponents> component_loaded{};

    // Pass 1: everything except component columns (they need the entity table).
    for (const Chunk& c : chunks) {
        core::ByteReader cr{c.payload};
        if (c.tag == kTagWorld) {
            tick = cr.get<std::uint64_t>();
            seed = cr.get<std::uint64_t>();
            next_persistent = cr.get<std::uint64_t>();
            have_world = cr.ok();
        } else if (c.tag == kTagTunables) {
            if (!world.tunables().read(cr, result.warnings)) {
                return fail("tunables chunk is truncated");
            }
        } else if (c.tag == kTagCommands) {
            CommandQueue& q = world.mutable_queue();
            const auto n = cr.get<std::uint64_t>();
            for (std::uint64_t i = 0; i < n && cr.ok(); ++i) {
                const Command cmd = read_command(cr);
                if (cr.ok()) {
                    (void)q.push(cmd, 0);
                }
            }
        } else if (c.tag == kTagRecords) {
            const std::string name = cr.get_string(256);
            TableBase* table = nullptr;
            for (std::size_t i = 0; i < reg.table_count(); ++i) {
                if (reg.table_at(i).name() == name) {
                    table = &reg.table_at(i);
                }
            }
            if (table == nullptr) {
                return fail(std::format("record type '{}' is not registered", name));
            }
            if (c.version != table->version()) {
                return fail(std::format("record type '{}': saved version {} but this build has {}",
                                        name, c.version, table->version()));
            }
            if (!table->read(cr, error)) {
                return fail(error);
            }
        } else if (c.tag == kTagEntities) {
            if (!ecs.read_entities(cr, error)) {
                return fail(error);
            }
            have_entities = true;
        } else if (c.tag != kTagComponent) {
            return fail(std::format("unknown chunk '{}'", chunk_tag_name(c.tag)));
        }
        if (!cr.ok()) {
            return fail(std::format("chunk {} is truncated", chunk_tag_name(c.tag)));
        }
        if (c.tag != kTagComponent && !cr.at_end()) {
            return fail(std::format("chunk {} has trailing bytes", chunk_tag_name(c.tag)));
        }
    }
    if (!have_world || !have_entities) {
        return fail("snapshot lacks the WRLD or ENTS chunk");
    }

    // Pass 2: component columns.
    for (const Chunk& c : chunks) {
        if (c.tag != kTagComponent) {
            continue;
        }
        core::ByteReader cr{c.payload};
        const std::string name = cr.get_string(256);
        ComponentId id = 0;
        if (!ecs.find_component(name, id)) {
            return fail(std::format("component '{}' is not registered", name));
        }
        if (ecs.ops(id).persistence != Persistence::Saved) {
            return fail(std::format("component '{}' is derived in this build but was saved", name));
        }
        if (!ecs.read_component(id, cr, error)) {
            return fail(error);
        }
        if (!cr.at_end()) {
            return fail(std::format("component '{}' has trailing bytes", name));
        }
        component_loaded[id] = true;
    }
    for (int id = 0; id < kMaxComponents; ++id) {
        const auto cid = static_cast<ComponentId>(id);
        if (ecs.is_registered(cid) && ecs.ops(cid).persistence == Persistence::Saved &&
            !component_loaded[cid]) {
            if (!ecs.entities(ComponentMask{1} << static_cast<unsigned>(id)).empty()) {
                return fail(std::format("component '{}' has entities but no data chunk",
                                        ecs.ops(cid).name));
            }
        }
    }

    reg.set_next_id(next_persistent);
    world.restore_clock(tick, seed);
    world.run_loaded_hooks();

    const std::uint64_t h = world.state_hash();
    if (h != stored_hash) {
        return fail(
            std::format("state hash after load is {:016x}, the file says {:016x}", h, stored_hash));
    }
    for (const std::string& w : result.warnings) {
        VIPER_LOG_WARN("snapshot", "{}", w);
    }
    result.ok = true;
    return result;
}

bool save_snapshot_file(const World& world, const std::filesystem::path& path) {
    const auto bytes = save_snapshot(world);
    return core::write_file(path, bytes);
}

LoadResult load_snapshot_file(World& world, const std::filesystem::path& path) {
    std::vector<std::uint8_t> bytes;
    if (!core::read_file(path, bytes)) {
        return fail(std::format("cannot read {}", path.string()));
    }
    return load_snapshot(world, bytes);
}

}  // namespace viper::sim
