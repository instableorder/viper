#include <viper/core/binary_io.hpp>

#include <array>
#include <fstream>
#include <system_error>

namespace viper::core {

bool read_file(const std::filesystem::path& path, std::vector<std::uint8_t>& out) {
    std::ifstream in{path, std::ios::binary};
    if (!in) {
        return false;
    }
    std::vector<std::uint8_t> data;
    std::array<char, 65536> buf{};
    while (in) {
        in.read(buf.data(), static_cast<std::streamsize>(buf.size()));
        const auto n = static_cast<std::size_t>(in.gcount());
        data.insert(data.end(), reinterpret_cast<const std::uint8_t*>(buf.data()),
                    reinterpret_cast<const std::uint8_t*>(buf.data()) + n);
    }
    if (in.bad()) {
        return false;
    }
    out = std::move(data);
    return true;
}

bool write_file(const std::filesystem::path& path, std::span<const std::uint8_t> data) {
    // Write next to the target, then rename, so a crash never leaves half a file.
    std::filesystem::path tmp = path;
    tmp += ".tmp";
    {
        std::ofstream out{tmp, std::ios::binary | std::ios::trunc};
        if (!out) {
            return false;
        }
        out.write(reinterpret_cast<const char*>(data.data()),
                  static_cast<std::streamsize>(data.size()));
        if (!out) {
            return false;
        }
    }
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return false;
    }
    return true;
}

}  // namespace viper::core
