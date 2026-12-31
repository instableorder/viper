#include <viper/core/dmath.hpp>
#include <viper/fight/fight.hpp>
#include <viper/sim/geo.hpp>

#include <charconv>
#include <cmath>
#include <vector>

namespace viper::fight {

namespace dm = core::dm;

namespace {
constexpr double kDeg = 0.017453292519943295;
constexpr double kRadToDeg = 57.29577951308232;

std::optional<flight::BanditBehaviour> parse_behaviour(std::string_view s) {
    if (s == "straight") {
        return flight::BanditBehaviour::Straight;
    }
    if (s == "weave") {
        return flight::BanditBehaviour::Weave;
    }
    if (s == "fight") {
        return flight::BanditBehaviour::Fight;
    }
    return std::nullopt;
}

bool parse_number(std::string_view s, double& out) {
    const auto [end, error] = std::from_chars(s.data(), s.data() + s.size(), out);
    return error == std::errc{} && end == s.data() + s.size() && std::isfinite(out);
}

}  // namespace

std::optional<Setup> parse_bandit(std::string_view s) {
    const std::size_t first = s.find(',');
    if (first == std::string_view::npos) {
        return std::nullopt;
    }
    const std::size_t second = s.find(',', first + 1);
    const bool named = second != std::string_view::npos;
    double range_nm = 0.0;
    double altitude_ft = 0.0;
    const std::optional<flight::BanditBehaviour> behaviour =
        parse_behaviour(named ? s.substr(second + 1) : "fight");
    if (!parse_number(s.substr(0, first), range_nm) ||
        !parse_number(s.substr(first + 1, named ? second - first - 1 : second), altitude_ft) ||
        !behaviour || range_nm <= 0.0) {
        return std::nullopt;
    }
    Setup bandit;
    bandit.range_nm = range_nm;
    bandit.altitude = altitude_ft * 0.3048;
    bandit.behaviour = *behaviour;
    return bandit;
}

Fight::Fight(sim::World& world, flight::Flight& flight, const std::filesystem::path& data_dir)
    : flight_(flight), navigation_(world) {
    const flight::BanditData data = flight::BanditData::load(data_dir / "ai" / "bandit_l1.csv");
    bandits_ = &flight.vehicles().add(
        std::make_unique<flight::BanditType>(world, flight.vehicles(), flight.environment(), data));
    radar_ = std::make_unique<avionics::Radar>(world, flight.vehicles());
    radar_->use_ground(&flight.environment().ground());
}

Fight::~Fight() = default;

sim::SimId Fight::player(const sim::World& world) const {
    for (const sim::VehicleState& v : flight_.vehicles().states(world)) {
        if (v.kind == flight::kind::kF16) {
            return v.id;
        }
    }
    return {};
}

bool Fight::populate(sim::World& world, const std::optional<Setup>& bandit,
                     const mission::Route& route) {
    std::optional<sim::VehicleState> jet;
    for (const sim::VehicleState& v : flight_.vehicles().states(world)) {
        if (v.kind == flight::kind::kF16) {
            jet = v;
            break;
        }
    }
    if (!jet) {
        return false;
    }

    const sim::Entity radar = radar_->install(world, jet->id);
    world.ecs().get<avionics::RadarState>(radar).mode = avionics::RadarMode::Search;
    // On the ground one stands at the first steerpoint already.
    const bool on_the_ground = flight_.view(world).data.weight_on_wheels;
    avionics::Navigation::load(world, jet->id, route, on_the_ground ? 2 : 1);
    if (!bandit) {
        return true;
    }

    // The bandit: range and bearing from the jet's nose, measured along the
    // jet's local level frame.
    const sim::geo::Geodetic g = sim::geo::to_geodetic(jet->ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Vec3 nose = sim::rotate(jet->attitude, {1.0, 0.0, 0.0});
    const double jet_heading = dm::atan2(sim::dot(nose, ned.east), sim::dot(nose, ned.north));
    const double bearing = jet_heading + bandit->bearing_deg * kDeg;
    const double range = bandit->range_nm * avionics::radar::kNmToM;
    const sim::Vec3 out = ned.north * dm::cos(bearing) + ned.east * dm::sin(bearing);
    const sim::geo::Geodetic at = sim::geo::to_geodetic(jet->ecef + out * range);
    const double back = bearing + 3.141592653589793;  // the line from the bandit to the jet
    flight::BanditSpawn spawn;
    spawn.lat_deg = at.latitude.si() * kRadToDeg;
    spawn.lon_deg = at.longitude.si() * kRadToDeg;
    spawn.altitude = bandit->altitude;
    spawn.heading_deg = back * kRadToDeg + bandit->heading_deg;
    spawn.speed = bandit->speed;
    spawn.behaviour = bandit->behaviour;
    spawn.target = jet->id;
    (void)bandits_->spawn(world, spawn);
    return true;
}

std::optional<avionics::Destination> Fight::destination(const sim::World& world) const {
    return avionics::Navigation::destination(world, player(world));
}

mission::Route Fight::route(const sim::World& world) const {
    return avionics::Navigation::route(world, player(world));
}

flight::AcmiRadar Fight::acmi_radar(const sim::World& world) const {
    const sim::SimId jet = player(world);
    const avionics::RadarView v = radar_->view(world, jet);
    flight::AcmiRadar a;
    a.mode = static_cast<int>(v.mode);
    a.azimuth = v.antenna_az;
    a.elevation = v.antenna_el;
    a.range = v.range_scale * avionics::radar::kNmToM;
    a.horizontal_beamwidth = avionics::radar::kAzBeamwidthDeg;
    a.vertical_beamwidth = avionics::radar::kElBeamwidthDeg;
    if (v.lock) {
        a.locked = true;
        a.locked_azimuth = v.lock->az;
        a.locked_elevation = v.lock->el;
        a.locked_range = v.lock->range;
        // What the antenna is locked on (the radar's own state; for the
        // replay file only).
        world.ecs().each_chunk<avionics::RadarState>(
            [&](std::uint32_t n, const sim::Entity*, const avionics::RadarState* rows) {
                for (std::uint32_t i = 0; i < n; ++i) {
                    if (rows[i].platform == jet) {
                        a.locked_object = rows[i].target.value;
                    }
                }
            });
    }
    return a;
}

}  // namespace viper::fight
