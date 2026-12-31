#include "flights.hpp"

#include <viper/core/log.hpp>
#include <viper/platform/platform.hpp>

#include <format>
#include <utility>

namespace viper::app {

namespace {

std::filesystem::path numbered(std::filesystem::path file, int number) {
    if (number > 1) {
        file.replace_filename(
            std::format("{}-{}{}", file.stem().string(), number, file.extension().string()));
    }
    return file;
}

}  // namespace

Flights::Flights(sim::World& world, fight::FlightWorld& flying, Files files)
    : world_(world), flying_(flying), files_(std::move(files)) {}

sim::LoadResult Flights::begin(std::vector<std::uint8_t> state) {
    sim::LoadResult loaded = load(state);
    if (loaded.ok) {
        state_ = std::move(state);
    }
    return loaded;
}

sim::LoadResult Flights::again() {
    if (state_.empty()) {
        return {.ok = false, .error = "no flight has begun yet", .warnings = {}};
    }
    return load(state_);
}

sim::LoadResult Flights::load(const std::vector<std::uint8_t>& state) {
    end();  // first: a recording ends at the tick the world has now
    sim::LoadResult loaded = flying_.session.load_snapshot(world_, state);
    if (!loaded.ok) {
        return loaded;
    }
    ++number_;
    if (!files_.recording.empty()) {
        recorder_.emplace(world_, platform::platform_tag());
    }
    if (!files_.acmi.empty()) {
        const std::filesystem::path file = numbered(files_.acmi, number_);
        acmi_.emplace(file, world_, flying_);
        if (!acmi_->ok()) {
            VIPER_LOG_ERROR("app", "cannot write {}", file.string());
            acmi_.reset();
        }
    }
    return loaded;
}

void Flights::end() {
    acmi_.reset();
    if (!recorder_) {
        return;
    }
    const sim::Recording recording = recorder_->finish();
    recorder_.reset();
    const std::filesystem::path file = numbered(files_.recording, number_);
    if (sim::save_recording_file(recording, file)) {
        VIPER_LOG_INFO("app",
                       "recorded {} commands to {} (replay: viper_headless --world flight "
                       "--replay FILE)",
                       recording.commands.size(), file.string());
    } else {
        VIPER_LOG_ERROR("app", "cannot write {}", file.string());
    }
}

void Flights::sample(const flight::JetView& jet) {
    if (acmi_) {
        acmi_->sample(world_, flying_, jet);
    }
}

}  // namespace viper::app
