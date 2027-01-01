#include "plan_check.hpp"

#include <viper/core/log.hpp>
#include <viper/fm/f16_data.hpp>

#include <exception>
#include <memory>
#include <utility>

namespace viper::app {

PlanCheck::PlanCheck(std::filesystem::path data)
    : data_(std::move(data)), thread_([this] { run(); }) {}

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
            answer =
                Answer{question.number, flight::check_route(question.route, question.spawn, jet)};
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
