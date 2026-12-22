// Detail-layer archetype ECS (DR-01), from the Phase 0b ECS spike.
//
// * Entity handle: 64 bits = 32-bit slot index | 32-bit generation, so a stale
//   handle never matches a reused slot. Handles are transient: never saved,
//   hashed or sent. Every entity also has a SimId from a per-world counter,
//   which saves and messages use.
// * Components are plain structs with a fixed id (0-63), a name, and a
//   persistence class. Saved components list their fields (fields.hpp);
//   derived components are rebuilt after a load. A component without a
//   persistence class does not compile (DR-08).
// * Iteration order is a pure function of state: archetypes are visited in
//   ascending component-mask order, rows in insertion order with swap-and-pop
//   removal. Nothing depends on addresses or creation history, so a world
//   rebuilt from a snapshot iterates exactly like the original.
//
// Engine components use ids 0-7; game components use 8-63.
#pragma once

#include <viper/core/hash.hpp>
#include <viper/sim/fields.hpp>
#include <viper/sim/id_index.hpp>
#include <viper/sim/ids.hpp>

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string_view>
#include <type_traits>
#include <vector>

namespace viper::sim {

struct Entity {
    static constexpr std::uint64_t kNullBits = ~0ULL;
    std::uint64_t bits = kNullBits;

    [[nodiscard]] constexpr std::uint32_t index() const noexcept {
        return static_cast<std::uint32_t>(bits & 0xFFFFFFFFULL);
    }
    [[nodiscard]] constexpr std::uint32_t generation() const noexcept {
        return static_cast<std::uint32_t>(bits >> 32U);
    }
    [[nodiscard]] constexpr bool is_null() const noexcept { return bits == kNullBits; }
    [[nodiscard]] static constexpr Entity make(std::uint32_t index, std::uint32_t gen) noexcept {
        return Entity{(static_cast<std::uint64_t>(gen) << 32U) | index};
    }
    friend constexpr bool operator==(Entity, Entity) noexcept = default;
};

using ComponentId = std::uint8_t;
using ComponentMask = std::uint64_t;
inline constexpr int kMaxComponents = 64;
inline constexpr ComponentId kFirstGameComponentId = 8;

enum class Persistence : std::uint8_t {
    Saved,    // in snapshots and the state hash; needs fields()
    Derived,  // rebuilt after load from saved state; not saved, not hashed
};

template <typename T>
concept Component = std::is_trivially_copyable_v<T> && std::is_default_constructible_v<T> &&
                    requires {
                        { T::kComponentId } -> std::convertible_to<ComponentId>;
                        { T::kComponentName } -> std::convertible_to<std::string_view>;
                        { T::kPersistence } -> std::convertible_to<Persistence>;
                        { T::kVersion } -> std::convertible_to<std::uint32_t>;
                    } && (T::kComponentId < kMaxComponents) &&
                    (T::kPersistence != Persistence::Saved || HasFields<T>);

template <Component T>
constexpr ComponentMask component_bit() noexcept {
    return ComponentMask{1} << T::kComponentId;
}

template <Component... Ts>
constexpr ComponentMask mask_of() noexcept {
    return (ComponentMask{0} | ... | component_bit<Ts>());
}

// Type-erased operations on a column of one component type.
struct ComponentOps {
    std::string_view name;
    std::uint32_t size = 0;
    std::uint32_t align = 0;
    std::uint32_t version = 0;
    Persistence persistence = Persistence::Derived;
    void (*hash)(const std::byte* column, std::uint32_t count, core::StateHasher& h) = nullptr;
    void (*write)(const std::byte* column, std::uint32_t count, core::ByteWriter& w) = nullptr;
    void (*read)(std::byte* column, std::uint32_t count, core::ByteReader& r) = nullptr;
};

template <Component T>
ComponentOps make_component_ops() {
    ComponentOps ops;
    ops.name = T::kComponentName;
    ops.size = sizeof(T);
    ops.align = alignof(T);
    ops.version = T::kVersion;
    ops.persistence = T::kPersistence;
    if constexpr (T::kPersistence == Persistence::Saved) {
        ops.hash = [](const std::byte* col, std::uint32_t n, core::StateHasher& h) {
            for (std::uint32_t i = 0; i < n; ++i) {
                T v;
                std::memcpy(&v, col + std::size_t{i} * sizeof(T), sizeof(T));
                hash_fields(h, v);
            }
        };
        ops.write = [](const std::byte* col, std::uint32_t n, core::ByteWriter& w) {
            for (std::uint32_t i = 0; i < n; ++i) {
                T v;
                std::memcpy(&v, col + std::size_t{i} * sizeof(T), sizeof(T));
                write_fields(w, v);
            }
        };
        ops.read = [](std::byte* col, std::uint32_t n, core::ByteReader& r) {
            for (std::uint32_t i = 0; i < n; ++i) {
                T v{};
                read_fields(r, v);
                std::memcpy(col + std::size_t{i} * sizeof(T), &v, sizeof(T));
            }
        };
    }
    return ops;
}

// True when `slot` is already taken by a component other than `name`.
// Registering the same component again is allowed.
[[nodiscard]] inline bool component_id_conflict(const ComponentOps& slot,
                                                std::string_view name) noexcept {
    return slot.size != 0 && slot.name != name;
}

class Ecs {
public:
    Ecs() = default;
    Ecs(const Ecs&) = delete;
    Ecs& operator=(const Ecs&) = delete;
    Ecs(Ecs&&) noexcept = default;
    Ecs& operator=(Ecs&&) noexcept = default;
    ~Ecs() = default;

    template <Component T>
    void register_component() {
        ComponentOps& slot = ops_[T::kComponentId];
        // Not an assert: Release builds must fail loudly too (runs once per component).
        if (component_id_conflict(slot, T::kComponentName)) {
            std::fprintf(stderr, "viper: component id %u used twice: '%.*s' and '%.*s'\n",
                         static_cast<unsigned>(T::kComponentId), static_cast<int>(slot.name.size()),
                         slot.name.data(), static_cast<int>(T::kComponentName.size()),
                         T::kComponentName.data());
            std::abort();
        }
        slot = make_component_ops<T>();
    }

    [[nodiscard]] bool is_registered(ComponentId id) const noexcept { return ops_[id].size != 0; }
    [[nodiscard]] const ComponentOps& ops(ComponentId id) const noexcept { return ops_[id]; }
    // Lookup by name: snapshots and tools only, never per tick.
    [[nodiscard]] bool find_component(std::string_view name, ComponentId& out) const noexcept;

    // Create an entity with default-initialised (zeroed) components.
    Entity create(ComponentMask mask);
    template <Component... Ts>
    Entity create() {
        return create(mask_of<Ts...>());
    }
    // Create with a given SimId (snapshot load). The id must be unused.
    Entity create_with_id(ComponentMask mask, SimId id);

    void destroy(Entity e);

    [[nodiscard]] bool alive(Entity e) const noexcept {
        const auto i = e.index();
        return !e.is_null() && i < slots_.size() && slots_[i].alive &&
               slots_[i].generation == e.generation();
    }

    [[nodiscard]] SimId sim_id(Entity e) const noexcept {
        assert(alive(e));
        const Slot& s = slots_[e.index()];
        return archetypes_[s.archetype].sim_ids[s.row];
    }

    // Find the live entity with this SimId (null handle if none).
    [[nodiscard]] Entity find(SimId id) const noexcept;

    template <Component T>
    [[nodiscard]] T& get(Entity e) noexcept {
        assert(alive(e));
        const Slot& s = slots_[e.index()];
        Archetype& a = archetypes_[s.archetype];
        assert((a.mask & component_bit<T>()) != 0 && "entity lacks this component");
        return column<T>(a)[s.row];
    }

    template <Component T>
    [[nodiscard]] const T& get(Entity e) const noexcept {
        assert(alive(e));
        const Slot& s = slots_[e.index()];
        const Archetype& a = archetypes_[s.archetype];
        assert((a.mask & component_bit<T>()) != 0 && "entity lacks this component");
        return column<T>(a)[s.row];
    }

    template <Component T>
    [[nodiscard]] bool has(Entity e) const noexcept {
        assert(alive(e));
        return (archetypes_[slots_[e.index()].archetype].mask & component_bit<T>()) != 0;
    }

    [[nodiscard]] ComponentMask mask(Entity e) const noexcept {
        assert(alive(e));
        return archetypes_[slots_[e.index()].archetype].mask;
    }

    template <Component T>
    void add(Entity e, const T& value) {
        migrate(e, mask(e) | component_bit<T>());
        get<T>(e) = value;
    }

    template <Component T>
    void remove(Entity e) {
        migrate(e, mask(e) & ~component_bit<T>());
    }

    // Calls fn(count, const Entity*, Ts*...) once per non-empty archetype that
    // has all of Ts, in deterministic order. Do not create, destroy, add or
    // remove components inside fn.
    template <Component... Ts, typename Fn>
    void each_chunk(Fn&& fn) {
        constexpr ComponentMask m = mask_of<Ts...>();
        const IterationGuard guard{*this};
        for (const std::uint32_t ai : order_) {
            Archetype& a = archetypes_[ai];
            if ((a.mask & m) != m || a.count == 0) {
                continue;
            }
            fn(a.count, static_cast<const Entity*>(a.entities.data()), column<Ts>(a)...);
        }
    }

    template <Component... Ts, typename Fn>
    void each_chunk(Fn&& fn) const {
        constexpr ComponentMask m = mask_of<Ts...>();
        for (const std::uint32_t ai : order_) {
            const Archetype& a = archetypes_[ai];
            if ((a.mask & m) != m || a.count == 0) {
                continue;
            }
            fn(a.count, static_cast<const Entity*>(a.entities.data()), column<Ts>(a)...);
        }
    }

    // Per-entity convenience over each_chunk: fn(Entity, Ts&...).
    template <Component... Ts, typename Fn>
    void each(Fn&& fn) {
        each_chunk<Ts...>([&fn](std::uint32_t n, const Entity* es, Ts*... cols) {
            for (std::uint32_t i = 0; i < n; ++i) {
                fn(es[i], cols[i]...);
            }
        });
    }

    // Read-only per-entity convenience over each_chunk: fn(Entity, const Ts&...).
    template <Component... Ts, typename Fn>
    void each(Fn&& fn) const {
        each_chunk<Ts...>([&fn](std::uint32_t n, const Entity* es, const Ts*... cols) {
            for (std::uint32_t i = 0; i < n; ++i) {
                fn(es[i], cols[i]...);
            }
        });
    }

    // Entities in iteration order, optionally only those with all of `mask`.
    [[nodiscard]] std::vector<Entity> entities(ComponentMask required = 0) const;

    [[nodiscard]] std::size_t alive_count() const noexcept { return alive_; }
    [[nodiscard]] std::size_t archetype_count() const noexcept { return archetypes_.size(); }
    [[nodiscard]] std::uint64_t next_sim_id() const noexcept { return next_sim_id_; }
    void set_next_sim_id(std::uint64_t v) noexcept { next_sim_id_ = v; }

    // Hash of every saved component, the SimIds and the id counter. Handles,
    // derived components and empty archetypes are not part of the state.
    void hash_into(core::StateHasher& h) const;

    // Snapshot support (snapshot.cpp): the entity table and the column data
    // of one saved component (version, row count, fields in entity-table order).
    void write_entities(core::ByteWriter& w) const;
    [[nodiscard]] bool read_entities(core::ByteReader& r, std::string& error);
    void write_component(ComponentId id, core::ByteWriter& w) const;
    [[nodiscard]] bool read_component(ComponentId id, core::ByteReader& r, std::string& error);

    // Remove every entity and reset the SimId counter (registrations stay).
    void clear();

private:
    struct Column {
        ComponentId component = 0;
        std::uint32_t size = 0;
        std::vector<std::byte> data;
    };

    struct Archetype {
        ComponentMask mask = 0;
        std::array<std::uint8_t, kMaxComponents> column_of{};
        std::vector<Column> columns;  // ascending component id
        std::vector<Entity> entities;
        std::vector<SimId> sim_ids;
        std::uint32_t count = 0;

        std::uint32_t push_row(Entity e, SimId id);
    };

    struct Slot {
        std::uint32_t archetype = 0;
        std::uint32_t row = 0;
        std::uint32_t generation = 0;
        bool alive = false;
    };

    struct IterationGuard {
        explicit IterationGuard(Ecs& ecs) noexcept : ecs_(ecs) { ++ecs_.iterating_; }
        IterationGuard(const IterationGuard&) = delete;
        IterationGuard& operator=(const IterationGuard&) = delete;
        IterationGuard(IterationGuard&&) = delete;
        IterationGuard& operator=(IterationGuard&&) = delete;
        ~IterationGuard() { --ecs_.iterating_; }
        Ecs& ecs_;
    };

    template <Component T>
    static T* column(Archetype& a) noexcept {
        return reinterpret_cast<T*>(a.columns[a.column_of[T::kComponentId]].data.data());
    }
    template <Component T>
    static const T* column(const Archetype& a) noexcept {
        return reinterpret_cast<const T*>(a.columns[a.column_of[T::kComponentId]].data.data());
    }

    std::uint32_t archetype_for(ComponentMask mask);
    Entity create_impl(ComponentMask mask, SimId id);
    void remove_row(std::uint32_t archetype, std::uint32_t row);
    void migrate(Entity e, ComponentMask new_mask);
    [[nodiscard]] std::uint64_t sim_id_at_slot(std::uint32_t slot) const noexcept;

    std::array<ComponentOps, kMaxComponents> ops_{};
    std::vector<Archetype> archetypes_;  // stable indices, creation order
    std::vector<std::uint32_t> order_;   // archetype indices by ascending mask
    std::vector<Slot> slots_;
    std::deque<std::uint32_t> free_slots_;  // FIFO: spreads generation use
    IdIndex by_sim_id_;                     // SimId -> slot
    std::size_t alive_ = 0;
    std::uint64_t next_sim_id_ = 1;
    int iterating_ = 0;
};

}  // namespace viper::sim
