#include "plan_check.hpp"

#include <viper/core/log.hpp>
#include <viper/fm/f16_data.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/units.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <format>
#include <memory>
#include <string>
#include <utility>

namespace viper::app {

namespace {

// Where one takes off and lands, the way begins and ends on the ground.
constexpr double kNearTheField = 3.0;        // miles
constexpr double kHighOverTheField = 500.0;  // feet

void look_at_ground(const mission::Route& route, const terrain::EnvironmentService& terrain,
                    PlanCheck::Answer& answer) {
    constexpr double kFoot = 0.3048;
    constexpr double kFinest = 0.2;   // miles
    constexpr double kMost = 1500.0;  // places to look at, more or less
    const auto height = [&terrain](double lat, double lon) {
        return terrain.elevation_msl(sim::degrees(lat), sim::degrees(lon)) / kFoot;
    };
    const std::vector<mission::Leg>& legs = answer.check.table.legs;
    double total = 0.0;
    for (const mission::Leg& leg : legs) {
        total += leg.way.distance_nm;
    }
    const auto on_the_field = [&](const mission::Steerpoint& s) {
        return s.altitude_ft < height(s.lat_deg, s.lon_deg) + kHighOverTheField;
    };
    const bool lands = !route.empty() && on_the_field(route.back());
    const double step = std::max(kFinest, total / kMost);
    double along = 0.0;
    for (std::size_t i = 0; i < legs.size(); ++i) {
        const mission::Steerpoint& from = route[i];
        const mission::Steerpoint& to = route[i + 1];
        const double miles = legs[i].way.distance_nm;
        const int parts = std::max(1, static_cast<int>(std::ceil(miles / step)));
        PlanCheck::LegGround leg{-1e9, 1e9};
        for (int k = i == 0 ? 0 : 1; k <= parts; ++k) {
            const double share = static_cast<double>(k) / parts;
            const double ground = height(std::lerp(from.lat_deg, to.lat_deg, share),
                                         std::lerp(from.lon_deg, to.lon_deg, share));
            const double here = along + miles * share;
            answer.ground.push_back({here, ground});
            leg.highest_ft = std::max(leg.highest_ft, ground);
            if (here > kNearTheField && !(lands && total - here < kNearTheField)) {
                leg.clearance_ft = std::min(
                    leg.clearance_ft, std::lerp(from.altitude_ft, to.altitude_ft, share) - ground);
            }
        }
        if (leg.clearance_ft == 1e9) {  // all of it is near the field
            leg.clearance_ft = 0.0;
        }
        if (leg.clearance_ft < 0.0) {
            answer.check.remarks.push_back(
                {true, std::format("{} to {} leads into the ground: it is {:.0f} ft too low", i + 1,
                                   i + 2, std::ceil(-leg.clearance_ft / 10.0) * 10.0)});
        }
        answer.legs.push_back(leg);
        along += miles;
    }
}

}  // namespace

PlanCheck::PlanCheck(std::filesystem::path data, std::filesystem::path theatre)
    : data_(std::move(data)), theatre_(std::move(theatre)), thread_([this] { run(); }) {}

PlanCheck::~PlanCheck() {
    {
        const std::lock_guard lock{mutex_};
        stop_ = true;
    }
    changed_.notify_all();
    thread_.join();
}

void PlanCheck::ask(Question question) {
    {
        const std::lock_guard lock{mutex_};
        question_ = std::move(question);
    }
    changed_.notify_all();
}

std::optional<PlanCheck::Answer> PlanCheck::take() {
    const std::lock_guard lock{mutex_};
    return std::exchange(answer_, std::nullopt);
}

void PlanCheck::wait() {
    std::unique_lock lock{mutex_};
    changed_.wait(lock, [this] { return !question_ && !busy_; });
}

void PlanCheck::run() {
    std::shared_ptr<const fm::F16Data> jet;
    // The thread's alone: a theatre is not to be shared.
    terrain::Theatre theatre;
    std::optional<terrain::EnvironmentService> ground;
    std::string error;
    if (theatre.open(theatre_, error)) {
        ground.emplace(theatre);
    } else {
        VIPER_LOG_WARN("app", "the planner has no terrain: {}", error);
    }
    std::unique_lock lock{mutex_};
    while (true) {
        changed_.wait(lock, [this] { return stop_ || question_; });
        if (stop_) {
            return;
        }
        const Question question = *std::exchange(question_, std::nullopt);
        busy_ = true;
        lock.unlock();
        std::optional<Answer> answer;
        try {
            if (!jet) {
                jet = fm::F16Data::load(data_ / "fm");
            }
            answer = Answer{
                question.number, flight::check_route(question.route, question.spawn, jet), {}, {}};
            if (ground) {
                look_at_ground(question.route, *ground, *answer);
            }
        } catch (const std::exception& e) {
            VIPER_LOG_ERROR("app", "the plan cannot be checked: {}", e.what());
        }
        lock.lock();
        busy_ = false;
        if (answer) {
            answer_ = std::move(answer);
        }
        changed_.notify_all();
    }
}

}  // namespace viper::app
