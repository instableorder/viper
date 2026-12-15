// Little-endian byte streams for snapshots, recordings and network messages
// (DR-08). Every value is written explicitly byte by byte, so the encoding is
// the same on every platform and never depends on struct layout or padding.
//
// ByteReader never reads past the end: a short or malformed input sets a
// sticky failure flag, every later read returns zero, and the caller checks
// ok() once at the end.
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace viper::core {

class ByteWriter {
public:
    template <typename T>
        requires(std::is_integral_v<T> && !std::is_same_v<T, bool>)
    void put(T value) {
        using U = std::make_unsigned_t<T>;
        auto u = static_cast<U>(value);
        for (std::size_t i = 0; i < sizeof(T); ++i) {
            bytes_.push_back(static_cast<std::uint8_t>(u & 0xffU));
            u = static_cast<U>(u >> 8U);
        }
    }

    void put(bool value) { bytes_.push_back(value ? 1U : 0U); }
    void put(double value) { put(std::bit_cast<std::uint64_t>(value)); }
    void put(float value) { put(std::bit_cast<std::uint32_t>(value)); }

    // Length-prefixed (u32) string.
    void put_string(std::string_view text) {
        put(static_cast<std::uint32_t>(text.size()));
        put_bytes(std::span{reinterpret_cast<const std::uint8_t*>(text.data()), text.size()});
    }

    void put_bytes(std::span<const std::uint8_t> data) {
        bytes_.insert(bytes_.end(), data.begin(), data.end());
    }

    // Overwrite a u64 written earlier (for sizes known only after the payload).
    void patch_u64(std::size_t offset, std::uint64_t value) {
        for (std::size_t i = 0; i < 8; ++i) {
            bytes_[offset + i] = static_cast<std::uint8_t>(value & 0xffU);
            value >>= 8U;
        }
    }

    [[nodiscard]] std::size_t size() const noexcept { return bytes_.size(); }
    [[nodiscard]] const std::vector<std::uint8_t>& bytes() const noexcept { return bytes_; }
    [[nodiscard]] std::vector<std::uint8_t> take() noexcept { return std::move(bytes_); }

private:
    std::vector<std::uint8_t> bytes_;
};

class ByteReader {
public:
    explicit ByteReader(std::span<const std::uint8_t> data) noexcept : data_(data) {}

    template <typename T>
        requires(std::is_integral_v<T> && !std::is_same_v<T, bool>)
    T get() noexcept {
        using U = std::make_unsigned_t<T>;
        if (!require(sizeof(T))) {
            return T{};
        }
        U u = 0;
        for (std::size_t i = 0; i < sizeof(T); ++i) {
            u = static_cast<U>(u | static_cast<U>(static_cast<U>(data_[pos_ + i]) << (8U * i)));
        }
        pos_ += sizeof(T);
        return static_cast<T>(u);
    }

    template <typename T>
        requires std::is_same_v<T, bool>
    bool get() noexcept {
        const auto b = get<std::uint8_t>();
        if (b > 1U) {
            failed_ = true;
        }
        return b == 1U;
    }

    template <typename T>
        requires std::is_same_v<T, double>
    double get() noexcept {
        return std::bit_cast<double>(get<std::uint64_t>());
    }

    template <typename T>
        requires std::is_same_v<T, float>
    float get() noexcept {
        return std::bit_cast<float>(get<std::uint32_t>());
    }

    std::string get_string(std::size_t max_size = 1U << 20U) {
        const auto n = get<std::uint32_t>();
        if (n > max_size || !require(n)) {
            failed_ = true;
            return {};
        }
        std::string s(reinterpret_cast<const char*>(data_.data() + pos_), n);
        pos_ += n;
        return s;
    }

    std::span<const std::uint8_t> get_bytes(std::size_t n) noexcept {
        if (!require(n)) {
            return {};
        }
        auto s = data_.subspan(pos_, n);
        pos_ += n;
        return s;
    }

    void fail() noexcept { failed_ = true; }
    [[nodiscard]] bool ok() const noexcept { return !failed_; }
    [[nodiscard]] bool at_end() const noexcept { return pos_ == data_.size(); }
    [[nodiscard]] std::size_t position() const noexcept { return pos_; }
    [[nodiscard]] std::size_t remaining() const noexcept { return data_.size() - pos_; }

private:
    bool require(std::size_t n) noexcept {
        if (failed_ || n > data_.size() - pos_) {
            failed_ = true;
            return false;
        }
        return true;
    }

    std::span<const std::uint8_t> data_;
    std::size_t pos_ = 0;
    bool failed_ = false;
};

// Whole-file helpers. They return false (and leave out untouched) on failure.
bool read_file(const std::filesystem::path& path, std::vector<std::uint8_t>& out);
bool write_file(const std::filesystem::path& path, std::span<const std::uint8_t> data);

}  // namespace viper::core
