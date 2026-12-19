#include "test_harness.hpp"

#include <viper/sim/ecs.hpp>
#include <viper/sim/registry.hpp>

#include <string_view>
#include <vector>

namespace {

using viper::sim::Ecs;
using viper::sim::Entity;
using viper::sim::Persistence;
using viper::sim::SimId;

struct A {
    static constexpr viper::sim::ComponentId kComponentId = 8;
    static constexpr std::string_view kComponentName = "test.A";
    static constexpr Persistence kPersistence = Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;
    double x = 0.0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("x", s.x);
    }
};

struct B {
    static constexpr viper::sim::ComponentId kComponentId = 9;
    static constexpr std::string_view kComponentName = "test.B";
    static constexpr Persistence kPersistence = Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;
    std::int32_t n = 0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("n", s.n);
    }
};

struct Cache {
    static constexpr viper::sim::ComponentId kComponentId = 10;
    static constexpr std::string_view kComponentName = "test.Cache";
    static constexpr Persistence kPersistence = Persistence::Derived;
    static constexpr std::uint32_t kVersion = 1;
    double value = 0.0;
};

// Negative cases for the Component concept; their members only feed static_asserts.
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-const-variable"
#endif
// A component without a persistence class must not satisfy the concept (DR-08).
struct Undeclared {
    static constexpr viper::sim::ComponentId kComponentId = 11;
    static constexpr std::string_view kComponentName = "test.Undeclared";
    static constexpr std::uint32_t kVersion = 1;
    double value = 0.0;
};
static_assert(!viper::sim::Component<Undeclared>);

// A saved component without a field list must not satisfy it either.
struct SavedWithoutFields {
    static constexpr viper::sim::ComponentId kComponentId = 12;
    static constexpr std::string_view kComponentName = "test.SavedWithoutFields";
    static constexpr Persistence kPersistence = Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;
    double value = 0.0;
};
static_assert(!viper::sim::Component<SavedWithoutFields>);
#if defined(__clang__)
#pragma clang diagnostic pop
#endif
static_assert(viper::sim::Component<Cache>);

void register_all(Ecs& ecs) {
    ecs.register_component<A>();
    ecs.register_component<B>();
    ecs.register_component<Cache>();
}

std::vector<std::uint64_t> sim_ids_in_order(const Ecs& ecs) {
    std::vector<std::uint64_t> ids;
    for (const Entity e : ecs.entities()) {
        ids.push_back(ecs.sim_id(e).value);
    }
    return ids;
}

}  // namespace

VIPER_TEST("ecs: handles are 32-bit index plus 32-bit generation") {
    const Entity e = Entity::make(7U, 3U);
    CHECK(e.index() == 7U);
    CHECK(e.generation() == 3U);
    CHECK(e.bits == ((3ULL << 32U) | 7ULL));
    CHECK(Entity{}.is_null());
}

VIPER_TEST("ecs: stale handles never match a reused slot") {
    Ecs ecs;
    register_all(ecs);
    const Entity a = ecs.create<A>();
    ecs.destroy(a);
    const Entity b = ecs.create<A>();
    CHECK(a.index() == b.index());  // slot reused
    CHECK(a.generation() != b.generation());
    CHECK(!ecs.alive(a));
    CHECK(ecs.alive(b));
}

VIPER_TEST("ecs: SimIds come from a counter and find() resolves them") {
    Ecs ecs;
    register_all(ecs);
    const Entity a = ecs.create<A>();
    const Entity b = ecs.create<A, B>();
    CHECK(ecs.sim_id(a).value == 1U);
    CHECK(ecs.sim_id(b).value == 2U);
    CHECK(ecs.find(SimId{2}) == b);
    ecs.destroy(b);
    CHECK(ecs.find(SimId{2}).is_null());
    const Entity c = ecs.create<A>();
    CHECK(ecs.sim_id(c).value == 3U);  // never reused
    // Many inserts and erases keep the index consistent.
    std::vector<Entity> es;
    es.reserve(500);
    for (int i = 0; i < 500; ++i) {
        es.push_back(ecs.create<A>());
    }
    for (std::size_t i = 0; i < es.size(); i += 3) {
        ecs.destroy(es[i]);
    }
    bool all_found = true;
    for (std::size_t i = 0; i < es.size(); ++i) {
        if (i % 3 == 0) {
            continue;
        }
        all_found = all_found && ecs.find(ecs.sim_id(es[i])) == es[i];
    }
    CHECK(all_found);
}

VIPER_TEST("ecs: add and remove keep values and move between archetypes") {
    Ecs ecs;
    register_all(ecs);
    const Entity e = ecs.create<A>();
    ecs.get<A>(e).x = 4.5;
    ecs.add<B>(e, {42});
    CHECK(ecs.has<B>(e));
    CHECK(ecs.get<A>(e).x == 4.5);
    CHECK(ecs.get<B>(e).n == 42);
    ecs.remove<B>(e);
    CHECK(!ecs.has<B>(e));
    CHECK(ecs.get<A>(e).x == 4.5);
}

VIPER_TEST("ecs: iteration order is by component mask, not creation history") {
    const auto masks = [](const Ecs& ecs) {
        std::vector<std::uint64_t> out;
        for (const Entity e : ecs.entities()) {
            out.push_back(ecs.mask(e));
        }
        return out;
    };
    Ecs first;
    register_all(first);
    (void)first.create<A, B>();  // archetype {A,B} created first
    (void)first.create<A>();
    Ecs second;
    register_all(second);
    (void)second.create<A>();  // archetype {A} created first
    (void)second.create<A, B>();
    const auto m1 = masks(first);
    CHECK(m1 == masks(second));
    CHECK(m1.size() == 2 && m1[0] < m1[1]);
}

VIPER_TEST("ecs: each_chunk visits matching entities in a stable order") {
    Ecs ecs;
    register_all(ecs);
    for (int i = 0; i < 10; ++i) {
        const Entity e = i % 2 == 0 ? ecs.create<A>() : ecs.create<A, B>();
        ecs.get<A>(e).x = static_cast<double>(i);
    }
    double sum = 0.0;
    int count = 0;
    ecs.each<A>([&](Entity, A& a) {
        sum += a.x;
        ++count;
    });
    CHECK(count == 10);
    CHECK(sum == 45.0);
    int with_b = 0;
    ecs.each<A, B>([&](Entity, A&, B&) { ++with_b; });
    CHECK(with_b == 5);
}

VIPER_TEST("ecs: hash ignores handles and derived components") {
    Ecs a;
    register_all(a);
    Ecs b;
    register_all(b);
    // Same SimIds and values, but b reaches them through different slots.
    const Entity tmp = b.create<A>();
    b.destroy(tmp);
    b.set_next_sim_id(1);
    for (Ecs* ecs : {&a, &b}) {
        const Entity e = ecs->create<A, Cache>();
        ecs->get<A>(e).x = 1.0;
    }
    b.each<Cache>([](Entity, Cache& c) { c.value = 99.0; });
    viper::core::StateHasher ha;
    viper::core::StateHasher hb;
    a.hash_into(ha);
    b.hash_into(hb);
    CHECK(ha.value() == hb.value());
}

VIPER_TEST("ecs: entity table and columns round-trip through bytes") {
    Ecs src;
    register_all(src);
    for (int i = 0; i < 20; ++i) {
        const Entity e = i % 3 == 0 ? src.create<A, B, Cache>() : src.create<A>();
        src.get<A>(e).x = static_cast<double>(i) * 0.25;
        if (src.has<B>(e)) {
            src.get<B>(e).n = -i;
        }
    }
    src.destroy(src.find(SimId{5}));
    viper::core::ByteWriter w;
    src.write_entities(w);
    src.write_component(A::kComponentId, w);
    src.write_component(B::kComponentId, w);

    Ecs dst;
    register_all(dst);
    viper::core::ByteReader r{w.bytes()};
    std::string error;
    CHECK(dst.read_entities(r, error));
    CHECK(dst.read_component(A::kComponentId, r, error));
    CHECK(dst.read_component(B::kComponentId, r, error));
    CHECK(r.at_end());
    CHECK(sim_ids_in_order(src) == sim_ids_in_order(dst));
    viper::core::StateHasher hs;
    viper::core::StateHasher hd;
    src.hash_into(hs);
    dst.hash_into(hd);
    CHECK(hs.value() == hd.value());
    CHECK(dst.next_sim_id() == src.next_sim_id());
}

namespace {

struct Stock {
    static constexpr std::string_view kRecordName = "test.Stock";
    static constexpr std::uint32_t kVersion = 1;
    std::int64_t count = 0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("count", s.count);
    }
};

struct Airframe {
    static constexpr std::string_view kRecordName = "test.Airframe";
    static constexpr std::uint32_t kVersion = 1;
    double hours = 0.0;
    viper::sim::PersistentId unit;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("hours", s.hours);
        v("unit", s.unit);
    }
};

}  // namespace

VIPER_TEST("registry: ids come from a counter and lookups work") {
    viper::sim::Registry reg;
    reg.register_record<Stock>();
    reg.register_record<Airframe>();
    const auto s1 = reg.insert(Stock{10});
    const auto a1 = reg.insert(Airframe{1.5, s1});
    const auto s2 = reg.insert(Stock{20});
    CHECK(s1.value == 1U);
    CHECK(a1.value == 2U);
    CHECK(s2.value == 3U);
    CHECK(reg.get<Stock>(s2)->count == 20);
    CHECK(reg.get<Stock>(a1) == nullptr);  // wrong table
    CHECK(reg.get<Airframe>(a1)->unit == s1);
    for (int i = 0; i < 1000; ++i) {
        (void)reg.insert(Stock{i});
    }
    CHECK(reg.get<Stock>(viper::sim::PersistentId{503})->count == 499);
}

VIPER_TEST("registry: rollback restores every edited record across tables") {
    viper::sim::Registry reg;
    reg.register_record<Stock>();
    reg.register_record<Airframe>();
    const auto from = reg.insert(Stock{5});
    const auto to = reg.insert(Stock{0});
    const auto af = reg.insert(Airframe{100.0, {}});

    reg.begin();
    reg.edit<Stock>(from)->count -= 10;
    reg.edit<Stock>(to)->count += 10;
    reg.edit<Airframe>(af)->hours = 0.0;
    reg.edit<Stock>(from)->count -= 1;  // edited twice
    reg.rollback();
    CHECK(reg.get<Stock>(from)->count == 5);
    CHECK(reg.get<Stock>(to)->count == 0);
    CHECK(reg.get<Airframe>(af)->hours == 100.0);

    reg.begin();
    reg.edit<Stock>(from)->count -= 5;
    reg.edit<Stock>(to)->count += 5;
    reg.commit();
    CHECK(reg.get<Stock>(from)->count == 0);
    CHECK(reg.get<Stock>(to)->count == 5);
    CHECK(reg.commits() == 1U);
    CHECK(reg.rollbacks() == 1U);
}

// A second component on a taken id is a conflict; the same component again is
// not. register_component aborts on a conflict in every build type; that
// wiring is covered by the ecs_dup_id_abort CTest, this checks the predicate.
VIPER_TEST("ecs: a duplicate component id is detected, re-registering is not") {
    Ecs ecs;
    ecs.register_component<A>();
    const auto& slot = ecs.ops(A::kComponentId);
    CHECK(!viper::sim::component_id_conflict(slot, A::kComponentName));
    CHECK(viper::sim::component_id_conflict(slot, std::string_view{"test.ClashesWithA"}));
    // An unused id never conflicts.
    CHECK(!viper::sim::component_id_conflict(ecs.ops(B::kComponentId), B::kComponentName));
    ecs.register_component<A>();  // same name, same id: allowed
    CHECK(ecs.is_registered(A::kComponentId));
}
