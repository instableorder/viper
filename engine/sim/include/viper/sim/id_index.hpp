// Open-addressing map from a 64-bit id to a 32-bit row (from the DR-01 spike).
//
// In-house instead of std::unordered_map, whose iteration order differs
// between standard libraries (DR-02). This index is never iterated: it only
// answers lookups, and the rows it points to live in ordered storage.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace viper::sim {

class IdIndex {
public:
    static constexpr std::uint32_t kNone = 0xFFFFFFFFU;

    // keys[row] must return the id stored at row; the index keeps only rows.
    template <typename KeyAt>
    [[nodiscard]] std::uint32_t find(std::uint64_t id, const KeyAt& key_at) const {
        if (slots_.empty()) {
            return kNone;
        }
        const std::size_t mask = slots_.size() - 1;
        for (std::size_t p = mix(id) & mask;; p = (p + 1) & mask) {
            const std::uint32_t row = slots_[p];
            if (row == kNone) {
                return kNone;
            }
            if (key_at(row) == id) {
                return row;
            }
        }
    }

    // Insert id -> row. The caller guarantees id is not present yet.
    template <typename KeyAt>
    void insert(std::uint64_t id, std::uint32_t row, std::size_t row_count, const KeyAt& key_at) {
        if ((row_count + 1) * 2 > slots_.size()) {
            rebuild(slots_.empty() ? 64 : slots_.size() * 2, row_count, key_at);
        }
        place(id, row);
    }

    // Rebuild from scratch for row_count rows (after erasing or reordering rows).
    template <typename KeyAt>
    void rebuild(std::size_t min_capacity, std::size_t row_count, const KeyAt& key_at) {
        std::size_t cap = 64;
        while (cap < min_capacity || cap < row_count * 2 + 2) {
            cap <<= 1U;
        }
        slots_.assign(cap, kNone);
        for (std::size_t r = 0; r < row_count; ++r) {
            const auto row = static_cast<std::uint32_t>(r);
            const std::uint64_t key = key_at(row);
            if (key != 0) {
                place(key, row);
            }
        }
    }

    // Change the row an existing id points to (after swap-and-pop moves).
    template <typename KeyAt>
    void update(std::uint64_t id, std::uint32_t new_row, const KeyAt& key_at) {
        const std::size_t mask = slots_.size() - 1;
        for (std::size_t p = mix(id) & mask;; p = (p + 1) & mask) {
            if (slots_[p] != kNone && key_at(slots_[p]) == id) {
                slots_[p] = new_row;
                return;
            }
        }
    }

    // Remove id (linear probing with backward-shift deletion).
    template <typename KeyAt>
    void erase(std::uint64_t id, const KeyAt& key_at) {
        const std::size_t mask = slots_.size() - 1;
        std::size_t p = mix(id) & mask;
        while (slots_[p] != kNone && key_at(slots_[p]) != id) {
            p = (p + 1) & mask;
        }
        if (slots_[p] == kNone) {
            return;
        }
        std::size_t hole = p;
        for (std::size_t q = (hole + 1) & mask; slots_[q] != kNone; q = (q + 1) & mask) {
            const std::size_t home = mix(key_at(slots_[q])) & mask;
            // Move q into the hole if its home is not in (hole, q] cyclically.
            const bool between =
                hole <= q ? (home > hole && home <= q) : (home > hole || home <= q);
            if (!between) {
                slots_[hole] = slots_[q];
                hole = q;
            }
        }
        slots_[hole] = kNone;
    }

    void clear() { slots_.clear(); }

private:
    static constexpr std::uint64_t mix(std::uint64_t x) noexcept {
        x ^= x >> 33U;
        x *= 0xFF51AFD7ED558CCDULL;
        x ^= x >> 33U;
        x *= 0xC4CEB9FE1A85EC53ULL;
        x ^= x >> 33U;
        return x;
    }

    void place(std::uint64_t id, std::uint32_t row) {
        const std::size_t mask = slots_.size() - 1;
        std::size_t p = mix(id) & mask;
        while (slots_[p] != kNone) {
            p = (p + 1) & mask;
        }
        slots_[p] = row;
    }

    std::vector<std::uint32_t> slots_;
};

}  // namespace viper::sim
