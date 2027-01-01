// Asks the flight model, on a thread of its own, whether the jet can fly a plan, and the terrain
// what is below it. Both take up to half a second.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/mission/route.hpp>
#include <viper/terrain/service.hpp>
#include <viper/ui/profile_element.hpp>

#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace viper::app {

class PlanCheck {
public:
    struct Question {
        std::uint64_t number = 0;
        mission::Route route;
        flight::Spawn spawn;  // time, wind and stores
    };
    struct LegGround {
        double highest_ft = 0.0;    // above the sea
        double clearance_ft = 0.0;  // the least; below 0: the leg goes through the ground
    };
    struct Answer {
        std::uint64_t number = 0;
        flight::RouteCheck check;
        // Empty without terrain.
        std::vector<ui::ProfileGround> ground;
        std::vector<LegGround> legs;
    };

    // `theatre`: its directory; without terrain if it cannot be opened.
    PlanCheck(std::filesystem::path data, std::filesystem::path theatre);
    PlanCheck(const PlanCheck&) = delete;
    PlanCheck& operator=(const PlanCheck&) = delete;
    PlanCheck(PlanCheck&&) = delete;
    PlanCheck& operator=(PlanCheck&&) = delete;
    ~PlanCheck();

    // In place of the last one, if that has not been begun.
    void ask(Question question);
    // The newest one, once.
    [[nodiscard]] std::optional<Answer> take();
    // Until all that was asked is answered.
    void wait();

private:
    void run();

    std::filesystem::path data_;
    std::filesystem::path theatre_;
    std::mutex mutex_;  // guards what follows
    std::condition_variable changed_;
    std::optional<Question> question_;
    std::optional<Answer> answer_;
    bool busy_ = false;
    bool stop_ = false;

    std::thread thread_;
};

}  // namespace viper::app
