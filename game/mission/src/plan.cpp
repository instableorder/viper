#include <viper/mission/plan.hpp>
#include <viper/mission/timetable.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

namespace viper::mission {

namespace {

constexpr std::size_t kMostChanges = 200;
constexpr double kClimbTo = 20'000.0;    // feet, after the take-off
constexpr double kLandingSpeed = 160.0;  // knots

// About ten metres: nobody places a steerpoint more exactly, and the file stays readable.
double rounded(double degrees) {
    return std::round(degrees * 1e4) / 1e4;
}

}  // namespace

void PlanEditor::begin_change() {
    before_.push_back(now_);
    if (before_.size() > kMostChanges) {
        before_.erase(before_.begin());
    }
    after_.clear();
    moving_.reset();
    ++revision_;
}

void PlanEditor::select(std::size_t i) {
    now_.selected = std::min(i, now_.plan.route.size() - 1);
}

bool PlanEditor::insert_at(std::size_t i, Steerpoint s) {
    if (now_.plan.route.size() >= kMostSteerpoints) {
        return false;
    }
    begin_change();
    now_.plan.route.insert(now_.plan.route.begin() + static_cast<std::ptrdiff_t>(i), std::move(s));
    now_.selected = i;
    return true;
}

bool PlanEditor::insert(const Place& at) {
    Steerpoint s;
    s.lat_deg = rounded(at.lat_deg);
    s.lon_deg = rounded(at.lon_deg);
    s.altitude_ft = now_.selected == 0 ? kClimbTo : steerpoint().altitude_ft;
    return insert_at(now_.selected + 1, std::move(s));
}

bool PlanEditor::insert_between(std::size_t i, const Place& at) {
    if (i + 1 >= now_.plan.route.size()) {
        return false;
    }
    const Steerpoint& from = now_.plan.route[i];
    const Steerpoint& to = now_.plan.route[i + 1];
    Steerpoint s;
    s.lat_deg = rounded(at.lat_deg);
    s.lon_deg = rounded(at.lon_deg);
    const double before = way_between(from, s).distance_nm;
    const double after = way_between(s, to).distance_nm;
    const double share = before + after > 0.0 ? before / (before + after) : 0.0;
    constexpr double kStep = 100.0;  // feet
    s.altitude_ft = std::round(std::lerp(from.altitude_ft, to.altitude_ft, share) / kStep) * kStep;
    s.speed_kt = to.speed_kt;
    if (!insert_at(i + 1, std::move(s))) {
        return false;
    }
    moving_ = i + 1;
    return true;
}

bool PlanEditor::insert_landing() {
    Steerpoint s = now_.plan.route.front();
    s.speed_kt = kLandingSpeed;
    return insert_at(now_.plan.route.size(), std::move(s));
}

bool PlanEditor::remove() {
    if (now_.selected == 0) {
        return false;
    }
    begin_change();
    now_.plan.route.erase(now_.plan.route.begin() + static_cast<std::ptrdiff_t>(now_.selected));
    --now_.selected;
    return true;
}

bool PlanEditor::move(std::size_t i, const Place& to) {
    if (i == 0 || i >= now_.plan.route.size()) {
        return false;
    }
    if (moving_ != i) {
        begin_change();
        moving_ = i;
    }
    ++revision_;
    now_.selected = i;
    now_.plan.route[i].lat_deg = rounded(to.lat_deg);
    now_.plan.route[i].lon_deg = rounded(to.lon_deg);
    return true;
}

std::string PlanEditor::change(std::string_view key, std::string_view value) {
    if (now_.selected == 0 && key != "name") {
        return "the first steerpoint is where one takes off";
    }
    Steerpoint changed = steerpoint();
    std::string problem = set_value(changed, key, value);
    if (problem.empty() && changed != steerpoint()) {
        begin_change();
        now_.plan.route[now_.selected] = std::move(changed);
    }
    return problem;
}

std::string PlanEditor::change_flight(std::string_view key, std::string_view value) {
    Flight changed = now_.plan.flight;
    std::string problem = set_value(changed, key, value);
    if (problem.empty() && changed != now_.plan.flight) {
        begin_change();
        now_.plan.flight = std::move(changed);
    }
    return problem;
}

void PlanEditor::replace(Plan plan) {
    begin_change();
    now_ = {.plan = std::move(plan)};
}

bool PlanEditor::go(std::vector<State>& from, std::vector<State>& to) {
    if (from.empty()) {
        return false;
    }
    to.push_back(std::exchange(now_, std::move(from.back())));
    from.pop_back();
    moving_.reset();
    ++revision_;
    return true;
}

bool PlanEditor::undo() {
    return go(before_, after_);
}

bool PlanEditor::redo() {
    return go(after_, before_);
}

}  // namespace viper::mission
