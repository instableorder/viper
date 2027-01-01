// Asks the flight model, on a thread of its own, whether the jet can fly a plan: that takes up
// to half a second.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/mission/route.hpp>

#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <optional>
#include <thread>

namespace viper::app {

class PlanCheck {
public:
    struct Question {
        std::uint64_t number = 0;
        mission::Route route;
        flight::Spawn spawn;  // time, wind and stores
    };
    struct Answer {
        std::uint64_t number = 0;
        flight::RouteCheck check;
    };

    explicit PlanCheck(std::filesystem::path data);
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
    std::mutex mutex_;  // guards what follows
    std::condition_variable changed_;
    std::optional<Question> question_;
    std::optional<Answer> answer_;
    bool busy_ = false;
    bool stop_ = false;

    std::thread thread_;
};

}  // namespace viper::app
