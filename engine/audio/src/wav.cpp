#include <viper/audio/wav.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>

namespace viper::audio {

namespace {

void put_u32(std::vector<char>& b, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        b.push_back(static_cast<char>((v >> (8 * i)) & 0xFFU));
    }
}
void put_u16(std::vector<char>& b, std::uint16_t v) {
    b.push_back(static_cast<char>(v & 0xFFU));
    b.push_back(static_cast<char>((v >> 8) & 0xFFU));
}
std::uint32_t get_u32(const char* p) {
    std::uint32_t v = 0;
    for (int i = 3; i >= 0; --i) {
        v = (v << 8) | static_cast<std::uint8_t>(p[i]);
    }
    return v;
}
std::uint16_t get_u16(const char* p) {
    return static_cast<std::uint16_t>(static_cast<std::uint8_t>(p[0]) |
                                      (static_cast<std::uint8_t>(p[1]) << 8));
}

}  // namespace

bool write_wav(const std::filesystem::path& path, std::span<const float> interleaved, int channels,
               int rate) {
    const auto data_bytes = static_cast<std::uint32_t>(interleaved.size() * 2);
    std::vector<char> b;
    b.reserve(44 + data_bytes);
    b.insert(b.end(), {'R', 'I', 'F', 'F'});
    put_u32(b, 36 + data_bytes);
    b.insert(b.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '});
    put_u32(b, 16);
    put_u16(b, 1);  // PCM
    put_u16(b, static_cast<std::uint16_t>(channels));
    put_u32(b, static_cast<std::uint32_t>(rate));
    put_u32(b, static_cast<std::uint32_t>(rate * channels * 2));
    put_u16(b, static_cast<std::uint16_t>(channels * 2));
    put_u16(b, 16);
    b.insert(b.end(), {'d', 'a', 't', 'a'});
    put_u32(b, data_bytes);
    for (const float x : interleaved) {
        const float c = std::clamp(x, -1.0F, 1.0F);
        const auto s = static_cast<std::int16_t>(std::lround(c * 32767.0F));
        put_u16(b, static_cast<std::uint16_t>(s));
    }
    std::ofstream f(path, std::ios::binary);
    f.write(b.data(), static_cast<std::streamsize>(b.size()));
    return static_cast<bool>(f);
}

bool read_wav(const std::filesystem::path& path, WavData& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        return false;
    }
    std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (b.size() < 44 || std::memcmp(b.data(), "RIFF", 4) != 0 ||
        std::memcmp(b.data() + 8, "WAVE", 4) != 0) {
        return false;
    }
    std::size_t pos = 12;
    bool fmt_ok = false;
    while (pos + 8 <= b.size()) {
        const std::uint32_t size = get_u32(b.data() + pos + 4);
        const char* body = b.data() + pos + 8;
        if (pos + 8 + size > b.size()) {
            return false;
        }
        if (std::memcmp(b.data() + pos, "fmt ", 4) == 0 && size >= 16) {
            if (get_u16(body) != 1 || get_u16(body + 14) != 16) {
                return false;
            }
            out.channels = get_u16(body + 2);
            out.rate = static_cast<int>(get_u32(body + 4));
            fmt_ok = true;
        } else if (std::memcmp(b.data() + pos, "data", 4) == 0 && fmt_ok) {
            out.samples.resize(size / 2);
            for (std::size_t i = 0; i < out.samples.size(); ++i) {
                const auto s = static_cast<std::int16_t>(get_u16(body + 2 * i));
                out.samples[i] = static_cast<float>(s) / 32767.0F;
            }
            return true;
        }
        pos += 8 + size + (size & 1U);
    }
    return false;
}

}  // namespace viper::audio
