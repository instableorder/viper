#include <viper/fight/acmi_log.hpp>
#include <viper/sim/sun.hpp>

#include <utility>

namespace viper::fight {

AcmiLog::AcmiLog(const std::filesystem::path& file, const sim::World& world,
                 const FlightWorld& flying)
    : writer_(file, "Viper flight", sim::utc_text(flying.session.flight.view(world).sim_days)),
      start_(world.tick()) {}

void AcmiLog::sample(const sim::World& world, const FlightWorld& flying,
                     const flight::JetView& jet) {
    constexpr sim::Tick kInterval = sim::kBaseRateHz / flight::AcmiWriter::kRateHz;
    const sim::Tick elapsed = world.tick() - start_;
    if (elapsed % kInterval != 0) {
        return;
    }
    const world::Environment& environment = flying.session.environment;
    const double above_ground =
        environment.has_ground() ? environment.height_above_ground(jet.ecef) : -1.0;
    const flight::AcmiRadar radar = flying.fight.acmi_radar(world);
    writer_.frame(static_cast<double>(elapsed) * sim::kTickSeconds, jet, above_ground, &radar);

    std::set<std::uint64_t> now;
    for (const sim::VehicleState& v : flying.session.flight.vehicles().states(world)) {
        if (v.kind != flight::kind::kF16) {
            writer_.object({.id = v.id.value, .ecef = v.ecef, .attitude = v.attitude},
                           environment.atmosphere().geoid_undulation);
            now.insert(v.id.value);
        }
    }
    for (const std::uint64_t id : aircraft_) {
        if (!now.contains(id)) {
            writer_.remove(id);
        }
    }
    aircraft_ = std::move(now);
}

}  // namespace viper::fight
