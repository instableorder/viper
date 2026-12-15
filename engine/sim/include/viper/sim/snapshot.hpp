// Snapshots (DR-08): the whole world at a tick boundary, in one versioned,
// chunked binary format. Saves, scenario files, replay keyframes and (later)
// network join-in-progress all use it. Loading a snapshot and continuing
// gives the same state hash as never having stopped.
//
// File layout (all integers little-endian):
//
//   magic "VIPRSNAP" | u32 format version | u32 chunk count
//   chunk*: u32 tag | u32 schema version | u32 compression | u32 reserved
//           | u64 payload size | payload
//   u64 state hash | u64 FNV-1a of every preceding byte
//
// Chunks: WRLD (tick, seed, id counters), TUNE (tunables by name), CMDQ
// (pending commands), RECD (one per registry table), ENTS (entity table),
// COMP (one per saved component type). Compression is 0 (none) for now; the
// field is there so zstd can be added without a format change.
//
// The world to load into must come from the same setup code (same component
// and record types, tunables and systems registered); its previous state is
// replaced.
#pragma once

#include <viper/sim/world.hpp>

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

namespace viper::sim {

inline constexpr std::uint32_t kSnapshotFormatVersion = 1;

[[nodiscard]] std::vector<std::uint8_t> save_snapshot(const World& world);

struct LoadResult {
    bool ok = false;
    std::string error;                  // set when !ok
    std::vector<std::string> warnings;  // tolerated differences (unknown tunables)
};

[[nodiscard]] LoadResult load_snapshot(World& world, std::span<const std::uint8_t> bytes);

bool save_snapshot_file(const World& world, const std::filesystem::path& path);
[[nodiscard]] LoadResult load_snapshot_file(World& world, const std::filesystem::path& path);

// Chunk helpers, shared with the replay format.
constexpr std::uint32_t chunk_tag(const char (&s)[5]) noexcept {
    return static_cast<std::uint32_t>(static_cast<unsigned char>(s[0])) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(s[1])) << 8U) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(s[2])) << 16U) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(s[3])) << 24U);
}

[[nodiscard]] std::string chunk_tag_name(std::uint32_t tag);

}  // namespace viper::sim
