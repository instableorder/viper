// The changes that one makes to a plan in the planner.
#pragma once

#include <viper/mission/route.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace viper::mission {

struct Place {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
};

// Every change can be undone. The first steerpoint stays where it is, and what the editor makes
// can be written to a file and read again. The plan must have a steerpoint.
class PlanEditor {
public:
    explicit PlanEditor(Plan plan) : now_{.plan = std::move(plan)} {}

    [[nodiscard]] const Plan& plan() const noexcept { return now_.plan; }
    [[nodiscard]] std::size_t selected() const noexcept { return now_.selected; }
    [[nodiscard]] const Steerpoint& steerpoint() const { return now_.plan.route[now_.selected]; }
    // Another one after every change of the plan.
    [[nodiscard]] std::uint64_t revision() const noexcept { return revision_; }

    void select(std::size_t i);

    // A new steerpoint after the selected one, as high as that; it becomes the selected one.
    // False if there are as many as there can be.
    bool insert(const Place& at);
    // Between steerpoint i and the next one: as high as the way is there, and as fast. Until
    // drop(), moving it belongs to the same change.
    bool insert_between(std::size_t i, const Place& at);
    // At the end: back at the first one, slow enough to land.
    bool insert_landing();
    // The selected one; the one before it is selected then.
    bool remove();
    // Until drop(), all moves of one steerpoint are one change.
    bool move(std::size_t i, const Place& to);
    void drop() noexcept { moving_.reset(); }
    // Of the selected one, as set_value(). Empty: done, else what is wrong.
    std::string change(std::string_view key, std::string_view value);
    // What the flight begins with, in the same way.
    std::string change_flight(std::string_view key, std::string_view value);
    void replace(Plan plan);

    [[nodiscard]] bool can_undo() const noexcept { return !before_.empty(); }
    [[nodiscard]] bool can_redo() const noexcept { return !after_.empty(); }
    bool undo();
    bool redo();

private:
    struct State {
        Plan plan;
        std::size_t selected = 0;
    };

    void begin_change();
    bool insert_at(std::size_t i, Steerpoint s);
    bool go(std::vector<State>& from, std::vector<State>& to);

    State now_;
    std::vector<State> before_;
    std::vector<State> after_;
    std::optional<std::size_t> moving_;
    std::uint64_t revision_ = 0;
};

}  // namespace viper::mission
