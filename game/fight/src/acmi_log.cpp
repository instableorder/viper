#include <viper/fight/acmi_log.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/sun.hpp>

#include <vector>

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

    std::vector<sim::EntityPose> others = flying.session.entities(world);
    const sim::SimId player = flying.session.flight.player();
    std::erase_if(others, [&](const sim::EntityPose& e) { return e.id == player.value; });
    flight::acmi_entities(writer_, world, environment, flying.session.library, others,
                          environment.atmosphere().geoid_undulation);
}

}  // namespace viper::fight
