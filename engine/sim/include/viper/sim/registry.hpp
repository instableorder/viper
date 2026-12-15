// Persistent-record registry for the DR-01 spike: 64-bit ids, dense storage in
// insertion order, an in-house open-addressing id->row index (no std::unordered_map,
// whose iteration order varies between standard libraries), and undo-log transactions.
#pragma once
#include <cassert>
#include <cstdint>
#include <vector>

#include "hash.hpp"

namespace reg {

enum class Kind : std::uint32_t { Airframe = 1, Unit = 2, Stock = 3 };

struct Record {  // 48 bytes, no padding
    std::uint64_t id;
    std::uint64_t owner;  // unit id (0 = none)
    std::int64_t qty;     // stocks: item count
    double hours;         // airframes: flight hours
    double fuelKg;        // airframes: fuel on board
    std::uint32_t type;
    Kind kind;
};
static_assert(sizeof(Record) == 48);

class Registry {
public:
    void reserve(std::size_t n) {
        recs_.reserve(n);
        std::size_t cap = 1;
        while (cap < n * 2) cap <<= 1;
        slots_.assign(cap, kEmpty);
    }

    void insert(const Record& r) {
        assert(!inTxn_);
        assert(find(r.id) == kEmpty);
        if ((recs_.size() + 1) * 2 > slots_.size()) rehash(slots_.size() * 2);
        recs_.push_back(r);
        place(r.id, static_cast<std::uint32_t>(recs_.size() - 1));
    }

    const Record* get(std::uint64_t id) const {
        auto i = find(id);
        return i == kEmpty ? nullptr : &recs_[i];
    }
    // Mutable access outside a transaction (hot per-tick writes like fuel burn).
    Record* direct(std::uint64_t id) {
        auto i = find(id);
        return i == kEmpty ? nullptr : &recs_[i];
    }

    // --- transactions -------------------------------------------------------
    void begin() { assert(!inTxn_); inTxn_ = true; undo_.clear(); }
    Record* edit(std::uint64_t id) {
        assert(inTxn_);
        auto i = find(id);
        if (i == kEmpty) return nullptr;
        undo_.push_back({i, recs_[i]});
        return &recs_[i];
    }
    void commit() { assert(inTxn_); inTxn_ = false; undo_.clear(); ++commits_; }
    void rollback() {
        assert(inTxn_);
        for (auto it = undo_.rbegin(); it != undo_.rend(); ++it) recs_[it->row] = it->before;
        undo_.clear();
        inTxn_ = false;
        ++rollbacks_;
    }

    void hashInto(spike::Hasher& h) const {
        h.u64(recs_.size());
        h.bytes(recs_.data(), recs_.size() * sizeof(Record));
    }
    std::size_t size() const { return recs_.size(); }
    std::uint64_t commits() const { return commits_; }
    std::uint64_t rollbacks() const { return rollbacks_; }
    const std::vector<Record>& records() const { return recs_; }

private:
    static constexpr std::uint32_t kEmpty = 0xFFFFFFFFu;
    struct Undo { std::uint32_t row; Record before; };

    static std::uint64_t mix(std::uint64_t x) {
        x ^= x >> 33; x *= 0xFF51AFD7ED558CCDull; x ^= x >> 33; x *= 0xC4CEB9FE1A85EC53ull; x ^= x >> 33;
        return x;
    }
    std::uint32_t find(std::uint64_t id) const {
        std::size_t m = slots_.size() - 1;
        for (std::size_t p = mix(id) & m;; p = (p + 1) & m) {
            std::uint32_t s = slots_[p];
            if (s == kEmpty) return kEmpty;
            if (recs_[s].id == id) return s;
        }
    }
    void place(std::uint64_t id, std::uint32_t row) {
        std::size_t m = slots_.size() - 1;
        std::size_t p = mix(id) & m;
        while (slots_[p] != kEmpty) p = (p + 1) & m;
        slots_[p] = row;
    }
    void rehash(std::size_t cap) {
        slots_.assign(cap, kEmpty);
        for (std::uint32_t i = 0; i < recs_.size(); ++i) place(recs_[i].id, i);
    }

    std::vector<Record> recs_;
    std::vector<std::uint32_t> slots_ = std::vector<std::uint32_t>(1, kEmpty);
    std::vector<Undo> undo_;
    bool inTxn_ = false;
    std::uint64_t commits_ = 0, rollbacks_ = 0;
};

}  // namespace reg
