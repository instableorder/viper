// Ground launch sites (W15 P1): a fixed site that searches, picks a
// track, tracks it and shoots at it by fixed rules. One entity per site
// with Kinematics (fixed), Signature (Ground), Health, Emitter,
// Designation and Site. Definitions are data: data/sites/<name>/site.csv,
// status tuning. The site's weapon is resolved from its codename to a
// WeaponLibrary index at spawn.
#pragma once

#include <viper/sensors/radar.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::sites {

// Site::state values (APPEND-ONLY: saved).
namespace state {
inline constexpr std::uint8_t kIdle = 0;
inline constexpr std::uint8_t kSearching = 1;
inline constexpr std::uint8_t kTracking = 2;
inline constexpr std::uint8_t kEngaging = 3;
inline constexpr std::uint8_t kReloading = 4;
inline constexpr std::uint8_t kSilent = 5;
inline constexpr std::uint8_t kDead = 6;
}  // namespace state

struct Site {
    static constexpr sim::ComponentId kComponentId = world::component::kSite;
    static constexpr std::string_view kComponentName = "sites.Site";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint16_t site_type = 0;  // index into site definitions
    std::uint8_t state = state::kSearching;
    sim::SimId track;
    std::uint32_t state_since_tick = 0;
    std::uint16_t rounds_ready = 0, rounds_stored = 0;
    std::uint32_t next_shot_tick = 0;
    std::uint8_t shots_at_track = 0;
    std::uint8_t emission_order = 0;  // script: 0 normal, 1 stay silent
    // 0 = unset. pick_since_tick is when the current pick was made
    // (reaction time runs from it); coast_since_tick is when the
    // current coast began. Both are saved: they decide promotion,
    // firing and track drops, so they belong in the snapshot/hash.
    std::uint32_t pick_since_tick = 0;
    std::uint32_t coast_since_tick = 0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("site_type", s.site_type);
        v("state", s.state);
        v("track", s.track);
        v("state_since_tick", s.state_since_tick);
        v("rounds_ready", s.rounds_ready);
        v("rounds_stored", s.rounds_stored);
        v("next_shot_tick", s.next_shot_tick);
        v("shots_at_track", s.shots_at_track);
        v("emission_order", s.emission_order);
        v("pick_since_tick", s.pick_since_tick);
        v("coast_since_tick", s.coast_since_tick);
    }
};

// One site kind as data (data/sites/<name>/site.csv). `weapon` is the
// codename, resolved to a WeaponLibrary index at spawn. Radar sites use
// the search/track RadarParams; a visual (WASP) site sets visual_range
// and leaves the radar reference ranges at 0.
struct SiteDefinition {
    std::string name;    // directory name
    std::string weapon;  // codename
    sensors::RadarParams search;
    sensors::RadarParams track;
    double acquire_time = 0.0;   // s, pick to track radar on
    double coast_time = 0.0;     // s, lost track before search resumes
    double reaction_time = 0.0;  // s, pick to first shot allowed
    std::uint16_t rounds_ready = 0;
    std::uint16_t rounds_stored = 0;
    double reload_time = 0.0;  // s
    std::uint16_t shots_at_track = 1;
    double min_shot_interval = 0.0;  // s
    double altitude_min = 0.0;       // m above ground
    double altitude_max = 0.0;       // m above ground
    double launch_zone_fraction = 1.0;
    double pick_hold_time = 0.0;  // s
    double visual_range = 0.0;    // m; > 0: visual detection, no radar
    double muzzle_speed = 0.0;    // m/s along the launch attitude
    std::uint8_t hardness = 0;
    double health = 1.0;
    double power = 0.0;            // emitter power, game units
    double beam_half_angle = 0.0;  // rad
};

// Reads data/sites/<name>/site.csv. Strict, like weapons/params.cpp: a
// missing, duplicate or unknown key, a non-finite value or a value out
// of its range throws std::runtime_error naming the file and key.
[[nodiscard]] SiteDefinition load_site_definition(const std::filesystem::path& dir);

// Every subdirectory of `data_sites`, sorted by directory name.
class SiteLibrary {
public:
    explicit SiteLibrary(const std::filesystem::path& data_sites);
    [[nodiscard]] const SiteDefinition& operator[](std::uint16_t type) const;
    [[nodiscard]] std::optional<std::uint16_t> find(std::string_view name) const;
    [[nodiscard]] std::size_t size() const noexcept { return defs_.size(); }

private:
    std::vector<SiteDefinition> defs_;
};

struct SiteSpawn {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    std::uint8_t side = 0;
    std::uint16_t site_type = 0;  // index into the SiteLibrary
};

// Create a site at ground level with Kinematics (fixed, body x north),
// Signature (Ground, hardness from data), Health, Emitter, Designation
// and Site. The weapon codename is resolved in `library` here; an
// unknown site_type or codename returns a null entity. The world and
// weapons components must be registered first.
sim::Entity spawn_site(sim::World& world, const world::Environment& env, const SiteLibrary& sites,
                       const weapons::WeaponLibrary& library, const SiteSpawn& spawn);

// Poses of every site, kind world::kind::kSite, sorted by id.
void collect_sites(const sim::World& world, std::vector<sim::EntityPose>& out);

class SitesSystem {
public:
    SitesSystem(sim::World& world, const world::Environment& env,
                const std::filesystem::path& data_sites, const weapons::WeaponLibrary& library);
    SitesSystem(const SitesSystem&) = delete;
    SitesSystem& operator=(const SitesSystem&) = delete;
    SitesSystem(SitesSystem&&) = delete;
    SitesSystem& operator=(SitesSystem&&) = delete;
    ~SitesSystem() = default;

    void set_event_sink(sim::EventBuffer* sink) noexcept { events_ = sink; }
    [[nodiscard]] const SiteLibrary& definitions() const noexcept { return sites_; }
    sim::Entity spawn(sim::World& world, const SiteSpawn& spawn) const {
        return spawn_site(world, env_, sites_, library_, spawn);
    }

    // Systems tick (100 Hz): acquire, slew, track validity, coast.
    void step_track(sim::World& world);
    // Tactical tick (10 Hz): pick, fire, reload, silent/dead.
    void step_decisions(sim::World& world);

private:
    const world::Environment& env_;
    const weapons::WeaponLibrary& library_;
    SiteLibrary sites_;
    sim::EventBuffer* events_ = nullptr;
};

}  // namespace viper::sites
