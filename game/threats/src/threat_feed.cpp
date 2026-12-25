#include <viper/core/dmath.hpp>
#include <viper/core/profile.hpp>
#include <viper/fm/table.hpp>
#include <viper/sensors/radar.hpp>
#include <viper/threats/threat_feed.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/seeker.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

namespace viper::threats {
namespace {

namespace dm = core::dm;

// A radar seeker transmits with the same nominal power as the jet's radar.
constexpr double kSeekerPower = 1.0;

bool covers(const sim::Vec3& axis, const sim::Vec3& from, const sim::Vec3& to, double half_angle) {
    const sim::Vec3 d = to - from;
    const double range = sim::norm(d);
    const double an = sim::norm(axis);
    if (!(range > 0.0) || !(an > 0.0)) {
        return false;
    }
    return dm::acos(std::clamp(sim::dot(axis, d) / (an * range), -1.0, 1.0)) <= half_angle;
}

Threat make_threat(ThreatKind kind, sim::SimId source, std::uint16_t type,
                   const world::Kinematics& receiver, const sim::Vec3& source_ecef, double signal) {
    const sim::Vec3 b = sim::rotate(sim::conjugate(receiver.attitude), source_ecef - receiver.ecef);
    Threat t;
    t.kind = kind;
    t.source = source;
    t.type = type;
    t.bearing_body[0] = dm::atan2(b.y, b.x);
    t.bearing_body[1] = dm::atan2(-b.z, std::sqrt(b.x * b.x + b.y * b.y));
    t.signal = signal;
    return t;
}

}  // namespace

double load_receiver_threshold(const std::filesystem::path& world_dir) {
    return fm::constant(fm::load_constants(world_dir / "receiver.csv"), "threshold");
}

void ThreatSources::gather(const sim::World& world, const weapons::WeaponLibrary& library) {
    const sim::Ecs& ecs = world.ecs();
    emitters_.clear();
    ecs.each<world::Kinematics, world::Emitter>(
        [&](sim::Entity e, const world::Kinematics& kin, const world::Emitter& em) {
            if (!em.on || em.kind == world::emitter::kNone) {
                return;
            }
            EmitterSource s{ecs.sim_id(e), kin, em, {}};
            if (ecs.has<world::Designation>(e)) {
                s.designation = ecs.get<world::Designation>(e);
            }
            emitters_.push_back(s);
        });

    seekers_.clear();
    ecs.each<weapons::MunitionBody, weapons::MunitionSeeker>(
        [&](sim::Entity e, const weapons::MunitionBody& b, const weapons::MunitionSeeker& sk) {
            if (b.phase == weapons::phase::kDead || b.phase == weapons::phase::kAttached) {
                return;
            }
            const weapons::WeaponDefinition& def = library[b.type];
            if (def.seeker.kind != weapons::SeekerKind::RadarActive ||
                (sk.state != weapons::seeker_state::kSearch &&
                 sk.state != weapons::seeker_state::kTrack) ||
                !weapons::seeker_radiating(ecs, e, b, sk, def, world.tick())) {
                return;
            }
            seekers_.push_back(
                {ecs.sim_id(e), b.type, b.s.ecef, sk.axis, def.seeker.field_of_view});
        });
}

void ThreatSources::heard_by(const world::Environment& env, double threshold, sim::SimId receiver,
                             const world::Kinematics& me, std::vector<Threat>& out) const {
    for (const EmitterSource& s : emitters_) {
        if (s.id == receiver) {
            continue;
        }
        const double signal = sensors::emitter_signal(s.emitter, s.kin, me.ecef);
        const bool on_me = s.designation.target == receiver;
        // The cheap gates first; line of sight (a terrain march) is last.
        if (s.emitter.kind != world::emitter::kLaser && !(signal > threshold)) {
            continue;
        }
        if (!env.line_of_sight(s.kin.ecef, me.ecef)) {
            continue;
        }
        const auto add = [&](ThreatKind kind) {
            out.push_back(make_threat(kind, s.id, 0, me, s.kin.ecef, signal));
        };
        if (s.emitter.kind == world::emitter::kLaser) {
            if (on_me && s.designation.kind == world::designation::kLaserSpot) {
                add(ThreatKind::LaserSpot);
            }
            continue;
        }
        if (s.emitter.kind == world::emitter::kSearchRadar &&
            covers(sim::rotate(s.kin.attitude, s.emitter.boresight_body), s.kin.ecef, me.ecef,
                   s.emitter.beam_half_angle)) {
            add(ThreatKind::SearchRadar);
        }
        if (on_me && s.designation.kind == world::designation::kTrack) {
            add(ThreatKind::TrackRadar);
        }
        if (on_me && s.designation.kind == world::designation::kIlluminate) {
            add(ThreatKind::Illumination);
        }
    }

    for (const SeekerSource& s : seekers_) {
        if (!covers(s.axis, s.ecef, me.ecef, s.half_angle) || !env.line_of_sight(s.ecef, me.ecef)) {
            continue;
        }
        const double range = std::max(sim::norm(me.ecef - s.ecef), 1.0);
        out.push_back(make_threat(ThreatKind::ActiveSeeker, s.id, s.type, me, s.ecef,
                                  kSeekerPower / (range * range)));
    }
}

ThreatFeed::ThreatFeed(sim::World& world, const world::Environment& env,
                       const weapons::WeaponLibrary& library,
                       const std::filesystem::path& world_dir)
    : env_(env), library_(library), threshold_(load_receiver_threshold(world_dir)) {
    weapons::register_components(world.ecs());
    world.add_system(sim::RateGroup::Systems, "threats.feed", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("threats.feed");
        update(w);
    });
}

std::span<const Threat> ThreatFeed::threats(sim::SimId receiver) const {
    const auto it = feeds_.find(receiver);
    if (it == feeds_.end()) {
        return {};
    }
    return it->second;
}

void ThreatFeed::rebuild(const sim::World& world) {
    feeds_.clear();
    seen_munitions_.clear();
    launches_.clear();
    update(world);
    for (auto& [id, list] : feeds_) {
        for (Threat& t : list) {
            t.new_this_update = 0;
        }
    }
}

void ThreatFeed::record_launches(const sim::World& world) {
    const sim::Ecs& ecs = world.ecs();
    std::vector<sim::SimId> flying;
    std::vector<Launch> fresh;
    ecs.each<weapons::MunitionBody>([&](sim::Entity e, const weapons::MunitionBody& b) {
        if (b.phase == weapons::phase::kDead || b.phase == weapons::phase::kAttached) {
            return;
        }
        const sim::SimId id = ecs.sim_id(e);
        flying.push_back(id);
        if (std::ranges::binary_search(seen_munitions_, id)) {
            return;
        }
        // From the age, not `now`: the round is first seen up to one Systems
        // period after its spawn.
        const auto age_ticks = static_cast<sim::Tick>(std::llround(b.s.age / sim::kTickSeconds));
        fresh.push_back({b.launcher, b.type, world.tick() - age_ticks});
    });
    std::ranges::sort(flying);
    seen_munitions_ = std::move(flying);

    std::ranges::stable_sort(fresh,
                             [](const Launch& a, const Launch& b) { return a.tick < b.tick; });
    launches_.insert(launches_.end(), fresh.begin(), fresh.end());
    if (launches_.size() > kLaunchRingSize) {
        launches_.erase(launches_.begin(),
                        launches_.end() - static_cast<std::ptrdiff_t>(kLaunchRingSize));
    }
}

void ThreatFeed::update(const sim::World& world) {
    record_launches(world);

    const sim::Ecs& ecs = world.ecs();
    sources_.gather(world, library_);

    std::map<sim::SimId, std::vector<Threat>> feeds;
    ecs.each<world::Kinematics, world::Signature>([&](sim::Entity e, const world::Kinematics& me,
                                                      const world::Signature& sig) {
        if (sig.category != world::category::kAir) {
            return;
        }
        const sim::SimId my_id = ecs.sim_id(e);
        std::vector<Threat>& list = feeds[my_id];

        sources_.heard_by(env_, threshold_, my_id, me, list);

        std::ranges::sort(list, [](const Threat& a, const Threat& b) {
            return std::tuple{b.signal, a.kind, a.source} < std::tuple{a.signal, b.kind, b.source};
        });
        const std::span<const Threat> previous = threats(my_id);
        for (Threat& t : list) {
            t.new_this_update = std::ranges::none_of(previous, [&t](const Threat& p) {
                return p.kind == t.kind && p.source == t.source;
            });
        }
    });
    feeds_ = std::move(feeds);
}

}  // namespace viper::threats
