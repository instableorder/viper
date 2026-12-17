// A tile pack (.vpk, theatre format 2): every tile of one level in one file.
// Written by tools/terrain/viper_terrain/pack.py, which documents the layout:
// a 16-byte header ("VPK1", level, count, reserved), an index of
// {u32 x, u32 y, u64 offset, u64 size} sorted by (x, y), then the tiles'
// bytes, unchanged from the loose files of format 1.
//
// The index is read at open; tiles are read on demand. Not thread safe: each
// thread that reads tiles opens its own Theatre (and so its own packs).
#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace viper::terrain {

class PackFile {
public:
    // False with a message if the file is missing or not a valid pack.
    [[nodiscard]] bool open(const std::filesystem::path& path, std::string& error);

    // The tile's bytes; false if the pack has no such tile or the read fails.
    [[nodiscard]] bool read(std::uint32_t x, std::uint32_t y, std::vector<std::uint8_t>& out);

    [[nodiscard]] std::uint32_t level() const noexcept { return level_; }
    [[nodiscard]] std::size_t size() const noexcept { return index_.size(); }
    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

private:
    struct Entry {
        std::uint32_t x, y;
        std::uint64_t offset, size;
    };
    std::filesystem::path path_;
    std::ifstream file_;
    std::uint64_t file_size_ = 0;
    std::uint32_t level_ = 0;
    std::vector<Entry> index_;  // sorted by (x, y)
};

}  // namespace viper::terrain
