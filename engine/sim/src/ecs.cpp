#include <viper/sim/ecs.hpp>

#include <algorithm>
#include <format>
#include <string>

namespace viper::sim {

namespace {

constexpr ComponentMask bit(int id) noexcept {
    return ComponentMask{1} << static_cast<unsigned>(id);
}

}  // namespace

bool Ecs::find_component(std::string_view name, ComponentId& out) const noexcept {
    for (int id = 0; id < kMaxComponents; ++id) {
        const ComponentOps& o = ops_[static_cast<std::size_t>(id)];
        if (o.size != 0 && o.name == name) {
            out = static_cast<ComponentId>(id);
            return true;
        }
    }
    return false;
}

std::uint32_t Ecs::Archetype::push_row(Entity e, SimId id) {
    const std::uint32_t row = count;
    entities.push_back(e);
    sim_ids.push_back(id);
    for (Column& c : columns) {
        c.data.resize(c.data.size() + c.size);  // value-initialised: zero bytes
    }
    ++count;
    return row;
}

std::uint64_t Ecs::sim_id_at_slot(std::uint32_t slot) const noexcept {
    const Slot& s = slots_[slot];
    return s.alive ? archetypes_[s.archetype].sim_ids[s.row].value : 0;
}

std::uint32_t Ecs::archetype_for(ComponentMask mask) {
    // order_ is sorted by mask: binary search for an existing archetype.
    const auto it = std::lower_bound(
        order_.begin(), order_.end(), mask,
        [this](std::uint32_t ai, ComponentMask m) { return archetypes_[ai].mask < m; });
    if (it != order_.end() && archetypes_[*it].mask == mask) {
        return *it;
    }
    Archetype a;
    a.mask = mask;
    for (int id = 0; id < kMaxComponents; ++id) {
        if ((mask & bit(id)) == 0) {
            continue;
        }
        const ComponentOps& o = ops_[static_cast<std::size_t>(id)];
        assert(o.size != 0 && "component not registered");
        a.column_of[static_cast<std::size_t>(id)] = static_cast<std::uint8_t>(a.columns.size());
        a.columns.push_back({static_cast<ComponentId>(id), o.size, {}});
    }
    const auto index = static_cast<std::uint32_t>(archetypes_.size());
    archetypes_.push_back(std::move(a));
    order_.insert(it, index);
    return index;
}

Entity Ecs::create(ComponentMask mask) {
    const SimId id{next_sim_id_++};
    return create_impl(mask, id);
}

Entity Ecs::create_with_id(ComponentMask mask, SimId id) {
    assert(id.valid() && find(id).is_null());
    if (id.value >= next_sim_id_) {
        next_sim_id_ = id.value + 1;
    }
    return create_impl(mask, id);
}

Entity Ecs::create_impl(ComponentMask mask, SimId id) {
    assert(iterating_ == 0 && "structural change during iteration");
    std::uint32_t index = 0;
    if (!free_slots_.empty()) {
        index = free_slots_.front();
        free_slots_.pop_front();
    } else {
        index = static_cast<std::uint32_t>(slots_.size());
        slots_.push_back({});
    }
    const std::uint32_t ai = archetype_for(mask);
    Slot& s = slots_[index];
    const Entity e = Entity::make(index, s.generation);
    s.archetype = ai;
    s.row = archetypes_[ai].push_row(e, id);
    // Index before marking the slot alive: a rebuild inside insert() must not
    // see the new entry, which insert() then places itself.
    by_sim_id_.insert(id.value, index, slots_.size(),
                      [this](std::uint32_t slot) { return sim_id_at_slot(slot); });
    s.alive = true;
    ++alive_;
    return e;
}

Entity Ecs::find(SimId id) const noexcept {
    if (!id.valid()) {
        return {};
    }
    const std::uint32_t slot =
        by_sim_id_.find(id.value, [this](std::uint32_t s) { return sim_id_at_slot(s); });
    if (slot == IdIndex::kNone) {
        return {};
    }
    return Entity::make(slot, slots_[slot].generation);
}

void Ecs::destroy(Entity e) {
    assert(iterating_ == 0 && "structural change during iteration");
    assert(alive(e));
    const auto key_at = [this](std::uint32_t slot) { return sim_id_at_slot(slot); };
    by_sim_id_.erase(sim_id(e).value, key_at);
    Slot& s = slots_[e.index()];
    remove_row(s.archetype, s.row);
    s.alive = false;
    ++s.generation;  // 32-bit: wraps after 4e9 reuses of one slot
    free_slots_.push_back(e.index());
    --alive_;
}

void Ecs::remove_row(std::uint32_t ai, std::uint32_t row) {
    Archetype& a = archetypes_[ai];
    const std::uint32_t last = a.count - 1;
    if (row != last) {
        const Entity moved = a.entities[last];
        a.entities[row] = moved;
        a.sim_ids[row] = a.sim_ids[last];
        for (Column& c : a.columns) {
            std::memcpy(c.data.data() + std::size_t{row} * c.size,
                        c.data.data() + std::size_t{last} * c.size, c.size);
        }
        slots_[moved.index()].row = row;
    }
    a.entities.pop_back();
    a.sim_ids.pop_back();
    for (Column& c : a.columns) {
        c.data.resize(c.data.size() - c.size);
    }
    a.count = last;
}

void Ecs::migrate(Entity e, ComponentMask new_mask) {
    assert(iterating_ == 0 && "structural change during iteration");
    Slot& s = slots_[e.index()];
    if (archetypes_[s.archetype].mask == new_mask) {
        return;
    }
    const std::uint32_t dst = archetype_for(new_mask);  // may reallocate archetypes_
    Archetype& from = archetypes_[s.archetype];
    Archetype& to = archetypes_[dst];
    const std::uint32_t new_row = to.push_row(e, from.sim_ids[s.row]);
    for (const Column& c : from.columns) {
        if ((new_mask & bit(c.component)) == 0) {
            continue;
        }
        Column& dc = to.columns[to.column_of[c.component]];
        std::memcpy(dc.data.data() + std::size_t{new_row} * c.size,
                    c.data.data() + std::size_t{s.row} * c.size, c.size);
    }
    remove_row(s.archetype, s.row);
    s.archetype = dst;
    s.row = new_row;
}

std::vector<Entity> Ecs::entities(ComponentMask required) const {
    std::vector<Entity> out;
    out.reserve(alive_);
    for (const std::uint32_t ai : order_) {
        const Archetype& a = archetypes_[ai];
        if ((a.mask & required) == required) {
            out.insert(out.end(), a.entities.begin(), a.entities.end());
        }
    }
    return out;
}

void Ecs::hash_into(core::StateHasher& h) const {
    h.add(next_sim_id_);
    h.add(static_cast<std::uint64_t>(alive_));
    for (const std::uint32_t ai : order_) {
        const Archetype& a = archetypes_[ai];
        if (a.count == 0) {
            continue;
        }
        h.add(a.mask);
        h.add(a.count);
        for (const SimId id : a.sim_ids) {
            h.add(id.value);
        }
        for (const Column& c : a.columns) {
            const ComponentOps& o = ops_[c.component];
            if (o.persistence == Persistence::Saved) {
                h.add(c.component);
                o.hash(c.data.data(), a.count, h);
            }
        }
    }
}

void Ecs::clear() {
    archetypes_.clear();
    order_.clear();
    slots_.clear();
    free_slots_.clear();
    by_sim_id_.clear();
    alive_ = 0;
    next_sim_id_ = 1;
}

// --- snapshot support ----------------------------------------------------
//
// ENTS: next_sim_id, archetype count, then per non-empty archetype (in
// iteration order): component names, row count, SimIds in row order.
// Component chunks: the rows of every archetype holding the component, in the
// same order. Names rather than ids make files survive id renumbering.

void Ecs::write_entities(core::ByteWriter& w) const {
    w.put(next_sim_id_);
    std::uint32_t non_empty = 0;
    for (const std::uint32_t ai : order_) {
        non_empty += archetypes_[ai].count != 0 ? 1U : 0U;
    }
    w.put(non_empty);
    for (const std::uint32_t ai : order_) {
        const Archetype& a = archetypes_[ai];
        if (a.count == 0) {
            continue;
        }
        w.put(static_cast<std::uint32_t>(a.columns.size()));
        for (const Column& c : a.columns) {
            w.put_string(ops_[c.component].name);
        }
        w.put(a.count);
        for (const SimId id : a.sim_ids) {
            w.put(id.value);
        }
    }
}

bool Ecs::read_entities(core::ByteReader& r, std::string& error) {
    clear();
    const auto next_id = r.get<std::uint64_t>();
    const auto archetype_count = r.get<std::uint32_t>();
    for (std::uint32_t i = 0; i < archetype_count && r.ok(); ++i) {
        const auto columns = r.get<std::uint32_t>();
        if (columns > static_cast<std::uint32_t>(kMaxComponents)) {
            error = "entity table: too many components in an archetype";
            return false;
        }
        ComponentMask mask = 0;
        for (std::uint32_t c = 0; c < columns && r.ok(); ++c) {
            const std::string name = r.get_string(256);
            ComponentId id = 0;
            if (!find_component(name, id)) {
                error = std::format("entity table: component '{}' is not registered", name);
                return false;
            }
            mask |= bit(id);
        }
        const auto rows = r.get<std::uint32_t>();
        if (!r.ok() || std::size_t{rows} * 8U > r.remaining()) {
            break;
        }
        for (std::uint32_t row = 0; row < rows; ++row) {
            const SimId id{r.get<std::uint64_t>()};
            if (!id.valid() || id.value >= next_id || !find(id).is_null()) {
                error = std::format("entity table: bad or duplicate SimId {}", id.value);
                return false;
            }
            create_impl(mask, id);
        }
    }
    if (!r.ok()) {
        error = "entity table: truncated";
        return false;
    }
    next_sim_id_ = next_id;
    return true;
}

void Ecs::write_component(ComponentId id, core::ByteWriter& w) const {
    const ComponentOps& o = ops_[id];
    w.put(o.version);
    std::uint64_t total = 0;
    for (const std::uint32_t ai : order_) {
        const Archetype& a = archetypes_[ai];
        if ((a.mask & bit(id)) != 0) {
            total += a.count;
        }
    }
    w.put(total);
    for (const std::uint32_t ai : order_) {
        const Archetype& a = archetypes_[ai];
        if ((a.mask & bit(id)) != 0 && a.count != 0) {
            o.write(a.columns[a.column_of[id]].data.data(), a.count, w);
        }
    }
}

bool Ecs::read_component(ComponentId id, core::ByteReader& r, std::string& error) {
    const ComponentOps& o = ops_[id];
    const auto version = r.get<std::uint32_t>();
    if (version != o.version) {
        // Migration functions arrive with the first real schema change.
        error = std::format("component '{}': saved version {} but this build has version {}",
                            o.name, version, o.version);
        return false;
    }
    const auto total = r.get<std::uint64_t>();
    std::uint64_t expected = 0;
    for (const std::uint32_t ai : order_) {
        const Archetype& a = archetypes_[ai];
        if ((a.mask & bit(id)) != 0) {
            expected += a.count;
        }
    }
    if (total != expected) {
        error = std::format("component '{}': {} rows saved but the entity table has {}", o.name,
                            total, expected);
        return false;
    }
    for (const std::uint32_t ai : order_) {
        Archetype& a = archetypes_[ai];
        if ((a.mask & bit(id)) != 0 && a.count != 0) {
            o.read(a.columns[a.column_of[id]].data.data(), a.count, r);
        }
    }
    if (!r.ok()) {
        error = std::format("component '{}': truncated", o.name);
        return false;
    }
    return true;
}

}  // namespace viper::sim
