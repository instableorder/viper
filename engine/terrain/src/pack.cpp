#include <viper/core/binary_io.hpp>
#include <viper/terrain/pack.hpp>

#include <algorithm>
#include <limits>

namespace viper::terrain {

namespace {
constexpr std::size_t kHeader = 16;
constexpr std::size_t kEntry = 24;
constexpr std::uint32_t kMaxTiles = 1U << 24U;
}  // namespace

bool PackFile::open(const std::filesystem::path& path, std::string& error) {
    path_ = path;
    index_.clear();
    file_.close();
    file_.clear();
    file_.open(path, std::ios::binary);
    if (!file_) {
        error = "cannot open " + path.string();
        return false;
    }
    file_.seekg(0, std::ios::end);
    file_size_ = static_cast<std::uint64_t>(file_.tellg());
    file_.seekg(0);
    std::vector<std::uint8_t> head(kHeader);
    if (!file_.read(reinterpret_cast<char*>(head.data()), static_cast<std::streamsize>(kHeader))) {
        error = path.string() + ": truncated pack header";
        return false;
    }
    core::ByteReader hr(head);
    const auto magic = hr.get_bytes(4);
    if (magic.size() != 4 || magic[0] != 'V' || magic[1] != 'P' || magic[2] != 'K' ||
        magic[3] != '1') {
        error = path.string() + " is not a VPK1 tile pack";
        return false;
    }
    level_ = hr.get<std::uint32_t>();
    const auto count = hr.get<std::uint32_t>();
    if (!hr.ok() || count > kMaxTiles) {
        error = path.string() + ": bad pack header";
        return false;
    }
    std::vector<std::uint8_t> raw(std::size_t{count} * kEntry);
    if (count > 0 && !file_.read(reinterpret_cast<char*>(raw.data()),
                                 static_cast<std::streamsize>(raw.size()))) {
        error = path.string() + ": truncated pack index";
        return false;
    }
    core::ByteReader r(raw);
    index_.resize(count);
    for (Entry& e : index_) {
        e.x = r.get<std::uint32_t>();
        e.y = r.get<std::uint32_t>();
        e.offset = r.get<std::uint64_t>();
        e.size = r.get<std::uint64_t>();
        if (e.offset > file_size_ || e.size > file_size_ - e.offset) {
            error = path.string() + ": pack entry outside the file";
            return false;
        }
    }
    const auto less = [](const Entry& a, const Entry& b) {
        return a.x != b.x ? a.x < b.x : a.y < b.y;
    };
    if (!r.ok() || !std::is_sorted(index_.begin(), index_.end(), less)) {
        error = path.string() + ": pack index not sorted";
        return false;
    }
    return true;
}

bool PackFile::read(std::uint32_t x, std::uint32_t y, std::vector<std::uint8_t>& out) {
    const auto it = std::lower_bound(
        index_.begin(), index_.end(), Entry{x, y, 0, 0},
        [](const Entry& a, const Entry& b) { return a.x != b.x ? a.x < b.x : a.y < b.y; });
    if (it == index_.end() || it->x != x || it->y != y || it->size == 0 ||
        it->size > std::numeric_limits<std::uint32_t>::max()) {
        return false;
    }
    out.resize(static_cast<std::size_t>(it->size));
    file_.clear();
    file_.seekg(static_cast<std::streamoff>(it->offset));
    return static_cast<bool>(
        file_.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(out.size())));
}

}  // namespace viper::terrain
