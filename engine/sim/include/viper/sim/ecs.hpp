// Minimal archetype ECS for the DR-01 spike.
// - Entity handle: 64 bits = 32-bit index | 32-bit generation.
// - Archetypes are kept in creation order; rows in insertion order with
//   swap-and-pop removal. Iteration order is therefore a pure function of the
//   sequence of operations: no pointers, hashes of addresses or unordered maps.
// - Components must be trivially copyable and free of padding (they are hashed raw).
#pragma once
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <type_traits>
#include <vector>

#include "hash.hpp"

namespace ecs {

using Entity = std::uint64_t;
inline constexpr std::uint32_t kIndexBits = 32;
inline constexpr std::uint64_t kIndexMask = 0xFFFFFFFFull;
inline constexpr std::uint64_t kGenMask = 0xFFFFFFFFull;
inline constexpr Entity kNull = ~0ull;

constexpr std::uint32_t indexOf(Entity e) { return std::uint32_t(e & kIndexMask); }
constexpr std::uint32_t genOf(Entity e) { return std::uint32_t(e >> kIndexBits); }
constexpr Entity makeEntity(std::uint32_t idx, std::uint32_t gen) { return (Entity(gen) << kIndexBits) | idx; }

using Mask = std::uint64_t;
inline constexpr int kMaxComponents = 64;

// Each component type declares `static constexpr int kId`.
template <class T>
constexpr Mask bit() { return Mask(1) << T::kId; }
template <class... Ts>
constexpr Mask maskOf() { return (Mask(0) | ... | bit<Ts>()); }

struct ComponentInfo {
    std::uint32_t size = 0;
};

class World {
public:
    template <class T>
    void registerComponent() {
        static_assert(std::is_trivially_copyable_v<T>);
        static_assert(T::kId >= 0 && T::kId < kMaxComponents);
        info_[T::kId].size = sizeof(T);
    }

    Entity create(Mask mask) {
        std::uint32_t idx;
        if (!freeList_.empty()) {
            idx = freeList_.front();  // FIFO: deterministic and spreads generation use
            freeList_.pop_front();
        } else {
            idx = static_cast<std::uint32_t>(slots_.size());
            assert(idx <= kIndexMask);
            slots_.push_back({});
        }
        Slot& s = slots_[idx];
        Entity e = makeEntity(idx, s.gen);
        s.arch = archetypeFor(mask);
        s.row = archs_[s.arch].pushRow(e);
        s.alive = true;
        ++alive_;
        return e;
    }

    bool alive(Entity e) const {
        auto i = indexOf(e);
        return i < slots_.size() && slots_[i].alive && slots_[i].gen == genOf(e);
    }

    void destroy(Entity e) {
        assert(alive(e));
        Slot& s = slots_[indexOf(e)];
        removeRow(s.arch, s.row);
        s.alive = false;
        s.gen = s.gen + 1;  // 32-bit generation: wraps after 4e9 reuses of one slot
        freeList_.push_back(indexOf(e));
        --alive_;
    }

    template <class T>
    T& get(Entity e) {
        assert(alive(e));
        const Slot& s = slots_[indexOf(e)];
        Archetype& a = archs_[s.arch];
        assert(a.mask & bit<T>());
        return reinterpret_cast<T*>(a.cols[a.colOf[T::kId]].data.data())[s.row];
    }

    template <class T>
    bool has(Entity e) const { return archs_[slots_[indexOf(e)].arch].mask & bit<T>(); }

    template <class T>
    void add(Entity e, const T& v) { migrate(e, archs_[slots_[indexOf(e)].arch].mask | bit<T>()); get<T>(e) = v; }
    template <class T>
    void remove(Entity e) { migrate(e, archs_[slots_[indexOf(e)].arch].mask & ~bit<T>()); }

    // Calls fn(count, Entity*, Ts*...) once per matching archetype, in creation order.
    template <class... Ts, class Fn>
    void eachChunk(Fn&& fn) {
        constexpr Mask m = maskOf<Ts...>();
        for (Archetype& a : archs_) {
            if ((a.mask & m) != m || a.count == 0) continue;
            fn(a.count, a.entities.data(), reinterpret_cast<Ts*>(a.cols[a.colOf[Ts::kId]].data.data())...);
        }
    }

    void hashInto(spike::Hasher& h) const {
        h.u64(alive_);
        for (const Archetype& a : archs_) {
            h.u64(a.mask);
            h.u64(a.count);
            h.bytes(a.entities.data(), a.count * sizeof(Entity));
            for (const Column& c : a.cols) h.bytes(c.data.data(), a.count * c.size);
        }
    }

    std::size_t aliveCount() const { return alive_; }
    std::size_t archetypeCount() const { return archs_.size(); }

private:
    struct Column {
        std::uint32_t comp = 0, size = 0;
        std::vector<std::byte> data;
    };
    struct Archetype {
        Mask mask = 0;
        std::array<std::uint8_t, kMaxComponents> colOf{};
        std::vector<Column> cols;  // ascending component id
        std::vector<Entity> entities;
        std::uint32_t count = 0;

        std::uint32_t pushRow(Entity e) {
            if (count == entities.size()) {
                std::size_t cap = entities.empty() ? 64 : entities.size() * 2;
                entities.resize(cap);
                for (Column& c : cols) c.data.resize(cap * c.size);  // zero-filled
            }
            entities[count] = e;
            for (Column& c : cols) std::memset(c.data.data() + std::size_t(count) * c.size, 0, c.size);
            return count++;
        }
    };
    struct Slot {
        std::uint32_t arch = 0, row = 0, gen = 0;
        bool alive = false;
    };

    std::uint32_t archetypeFor(Mask mask) {
        for (std::uint32_t i = 0; i < archs_.size(); ++i)
            if (archs_[i].mask == mask) return i;
        Archetype a;
        a.mask = mask;
        for (int id = 0; id < kMaxComponents; ++id) {
            if (!(mask & (Mask(1) << id))) continue;
            assert(info_[id].size);
            a.colOf[id] = static_cast<std::uint8_t>(a.cols.size());
            a.cols.push_back({std::uint32_t(id), info_[id].size, {}});
        }
        archs_.push_back(std::move(a));
        return static_cast<std::uint32_t>(archs_.size() - 1);
    }

    void removeRow(std::uint32_t ai, std::uint32_t row) {
        Archetype& a = archs_[ai];
        std::uint32_t last = a.count - 1;
        if (row != last) {
            Entity moved = a.entities[last];
            a.entities[row] = moved;
            for (Column& c : a.cols)
                std::memcpy(c.data.data() + std::size_t(row) * c.size, c.data.data() + std::size_t(last) * c.size, c.size);
            slots_[indexOf(moved)].row = row;
        }
        a.count = last;
    }

    void migrate(Entity e, Mask newMask) {
        Slot& s = slots_[indexOf(e)];
        if (archs_[s.arch].mask == newMask) return;
        std::uint32_t dst = archetypeFor(newMask);  // may reallocate archs_
        Archetype& from = archs_[s.arch];
        Archetype& to = archs_[dst];
        std::uint32_t newRow = to.pushRow(e);
        for (const Column& c : from.cols) {
            if (!(newMask & (Mask(1) << c.comp))) continue;
            Column& dc = to.cols[to.colOf[c.comp]];
            std::memcpy(dc.data.data() + std::size_t(newRow) * c.size, c.data.data() + std::size_t(s.row) * c.size, c.size);
        }
        removeRow(s.arch, s.row);
        s.arch = dst;
        s.row = newRow;
    }

    std::array<ComponentInfo, kMaxComponents> info_{};
    std::vector<Archetype> archs_;
    std::vector<Slot> slots_;
    std::deque<std::uint32_t> freeList_;
    std::size_t alive_ = 0;
};

}  // namespace ecs
