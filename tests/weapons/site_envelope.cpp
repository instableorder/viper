// W15 P2 envelope test: drones on altitude x offset x speed grids past
// a MAMBA site on flat ground and past one behind a synthetic ridge,
// plus receding, parallel (ridge-behind) and horizon probes. Records
// detected / tracked / shot / hit per cell, compares against the
// golden table (tests/weapons/scenarios/golden/site_envelope.csv,
// --record regenerates it; --no-golden skips the exact comparison on
// non-clang platforms), and asserts the plan's envelope checks. The
// ground doubles are synthetic, matching the unit-test pattern:
// FlatGround for the flat theatre, RidgeGround for the masked one,
// HorizonGround (a flat plane with a spherical line of sight) for the
// radar-horizon probe.
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/world.hpp>
#include <viper/targets/drone.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <set>
#include <string>
#include <vector>

namespace sim = viper::sim;
namespace wd = viper::world;
namespace tg = viper::targets;
namespace wp = viper::weapons;
namespace st = viper::sites;
namespace session = viper::session;

namespace {

constexpr double kLat = 36.6;
constexpr double kLon = -115.5;
constexpr double kRidgeHeight = 1200.0;
constexpr double kRidgeNear = 3000.0;  // north offset of the near ramp
constexpr double kRidgeFar = 7000.0;   // north offset of the far ramp
constexpr double kRamp = 1000.0;
constexpr double kEarthRadius = 6371000.0;
constexpr double kHorizonSpawn = 70000.0;  // beyond the 200 m horizon

// Ground flat at 0 except a ridge running east-west at north offsets
// [kRidgeNear, kRidgeFar] (plateau kRidgeHeight, linear ramps). The site
// sits at offset 0, on flat ground.
class RidgeGround final : public sim::Ground {
public:
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        up = -ned_.down;
        const double north = sim::dot(ecef - site_ecef_, ned_.north);
        double elev = 0.0;
        if (north > kRidgeNear - kRamp && north < kRidgeFar + kRamp) {
            const double rise = (north - (kRidgeNear - kRamp)) / kRamp;
            const double fall = (kRidgeFar + kRamp - north) / kRamp;
            elev = kRidgeHeight * std::min({1.0, rise, fall});
        }
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        return g.height.si() - elev;
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        sim::Vec3 up;
        if (height_above(a, up) < 0.0 || height_above(b, up) < 0.0) {
            return false;
        }
        constexpr int kSamples = 32;
        for (int i = 1; i <= kSamples; ++i) {
            if (height_above(a + (b - a) * (static_cast<double>(i) / (kSamples + 1)), up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& /*ecef*/) const override {
        return sim::SurfaceKind::Bare;
    }

    sim::Vec3 site_ecef_{};
    sim::geo::NedFrame ned_{};
};

// Flat ground at 0 whose line of sight dips below a spherical Earth:
// a segment is blocked when its closest approach to the Earth's centre
// (site position minus the local up times the radius) falls inside the
// sphere. This is the radar horizon: low drones are invisible until
// they close inside it, whatever the radar's range budget says.
class HorizonGround final : public sim::Ground {
public:
    void place(const sim::Vec3& site_ecef) {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(site_ecef);
        ned_ = sim::geo::ned_frame(g.latitude, g.longitude);
        centre_ = site_ecef + ned_.down * kEarthRadius;
    }
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        up = -ned_.down;
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        return g.height.si();
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        sim::Vec3 up;
        if (height_above(a, up) < 0.0 || height_above(b, up) < 0.0) {
            return false;
        }
        const sim::Vec3 d = b - a;
        const double dd = sim::dot(d, d);
        double t = dd > 0.0 ? std::clamp(sim::dot(centre_ - a, d) / dd, 0.0, 1.0) : 0.0;
        const sim::Vec3 closest = a + d * t;
        return sim::norm(closest - centre_) >= kEarthRadius - 1.0;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& /*ecef*/) const override {
        return sim::SurfaceKind::Bare;
    }

private:
    sim::Vec3 centre_{};
    sim::geo::NedFrame ned_{};
};

struct Cell {
    std::string mode;    // inbound | receding | parallel | horizon
    std::string ground;  // flat | ridge | horizon
    double alt = 0.0;
    double offset = 0.0;
    double speed = 0.0;
    bool detected = false;
    bool tracked = false;
    int shots = 0;
    bool hit = false;
    bool crashed = false;             // dead with no shot at it: a ground contact, not a kill
    double first_detect_range = 0.0;  // range to the drone when first picked
    double first_shot_range = 0.0;    // range to the drone when first shot fired; 0: no shot
};

Cell run_cell(const std::string& mode, const std::string& ground_name, sim::Ground& ground,
              double alt, double offset, double speed, const tg::DroneData& drone_data,
              double spawn_dist = 8000.0) {
    sim::World world(7);
    session::Session session(world, VIPER_DATA_DIR, &ground);
    sim::Vehicles vehicles(world);
    tg::DroneType& drone_type =
        vehicles.add(std::make_unique<tg::DroneType>(world, session.environment, drone_data));

    st::SiteSpawn spawn;
    spawn.lat_deg = kLat;
    spawn.lon_deg = kLon;
    spawn.side = 0;
    spawn.site_type = session.sites.definitions().find("mamba_battery").value_or(0);
    const sim::Entity site = session.sites.spawn(world, spawn);
    const sim::SimId site_id = world.ecs().sim_id(site);
    const sim::Vec3 site_ecef = world.ecs().get<wd::Kinematics>(site).ecef;

    const sim::geo::Geodetic g0{sim::degrees(kLat), sim::degrees(kLon), sim::metres(0.0)};
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g0.latitude, g0.longitude);
    sim::Vec3 start = site_ecef + ned.north * spawn_dist + ned.east * offset;
    double heading = 180.0;
    if (mode == "receding") {
        // South of the site, heading south: away from it, range opening.
        start = site_ecef - ned.north * spawn_dist + ned.east * offset;
        heading = 180.0;
    } else if (mode == "parallel") {
        // offset is the north offset of the eastbound line: 9000 m is
        // past the far ramp (flat ground, masked by the ridge), 7000 m
        // is on the plateau (a 1500 m drone is above it, still masked).
        start = site_ecef + ned.north * offset - ned.east * 8000.0;
        heading = 90.0;
    } else if (mode == "horizon") {
        start = site_ecef + ned.north * kHorizonSpawn;
        heading = 180.0;
    }
    const sim::geo::Geodetic sg = sim::geo::to_geodetic(start);
    tg::DroneSpawn ds;
    ds.lat_deg = sim::to_degrees(sg.latitude);
    ds.lon_deg = sim::to_degrees(sg.longitude);
    ds.altitude = alt;
    ds.heading_deg = heading;
    ds.speed = speed;
    ds.side = 1;
    const sim::Entity drone = drone_type.spawn(world, ds);
    if (mode == "parallel") {
        // Masking debug: heights over the ground double and the LOS
        // from the site, at spawn. A masked cell needs drone height
        // above ground > 0 and line_of_sight == false.
        sim::Vec3 up;
        const double site_h = ground.height_above(site_ecef, up);
        const sim::Vec3 drone_ecef = world.ecs().get<wd::Kinematics>(drone).ecef;
        const double drone_h = ground.height_above(drone_ecef, up);
        std::fprintf(stderr,
                     "parallel debug alt=%g north=%g: site height_above=%.1f "
                     "drone height_above=%.1f ridge plateau=%.1f los=%u\n",
                     alt, offset, site_h, drone_h, kRidgeHeight,
                     ground.line_of_sight(site_ecef, drone_ecef));
    }

    const sim::Tick max_steps =
        static_cast<sim::Tick>(mode == "horizon" ? 330 : 130) * sim::kBaseRateHz;
    Cell cell;
    cell.mode = mode;
    cell.ground = ground_name;
    cell.alt = alt;
    cell.offset = offset;
    cell.speed = speed;
    std::set<std::uint64_t> seen_muns;
    for (sim::Tick step = 0; step < max_steps; ++step) {
        world.step();
        sim::Ecs& ecs = world.ecs();
        const st::Site& s = ecs.get<st::Site>(site);
        if (!cell.detected && s.track.valid()) {
            cell.detected = true;
            cell.first_detect_range = sim::norm(ecs.get<wd::Kinematics>(drone).ecef - site_ecef);
        }
        cell.tracked =
            cell.tracked || s.state == st::state::kTracking || s.state == st::state::kEngaging;
        std::vector<sim::Entity> fresh;
        ecs.each<wp::MunitionBody>([&](sim::Entity e, const wp::MunitionBody& b) {
            if (b.launcher == site_id && !seen_muns.contains(ecs.sim_id(e).value)) {
                seen_muns.insert(ecs.sim_id(e).value);
                fresh.push_back(e);
            }
        });
        for (std::size_t i = 0; i < fresh.size(); ++i) {
            ++cell.shots;
            if (cell.first_shot_range == 0.0) {
                cell.first_shot_range = sim::norm(ecs.get<wd::Kinematics>(drone).ecef - site_ecef);
            }
        }
        const wd::Health& health = ecs.get<wd::Health>(drone);
        const wd::Kinematics& kin = ecs.get<wd::Kinematics>(drone);
        if (health.dead) {
            cell.hit = cell.shots > 0;
            cell.crashed = !cell.hit;
            break;
        }
        const sim::Vec3 rel = kin.ecef - site_ecef;
        if (mode == "parallel") {
            if (sim::dot(rel, ned.east) > 9000.0) {
                break;
            }
        } else if (mode == "receding") {
            if (sim::dot(rel, ned.north) > 9000.0) {
                break;
            }
        } else if (sim::dot(rel, ned.north) < -9000.0) {
            break;  // passed the site
        }
    }
    return cell;
}

const Cell* find_cell(const std::vector<Cell>& cells, const std::string& mode,
                      const std::string& ground, double alt, double offset, double speed) {
    for (const Cell& c : cells) {
        if (c.mode == mode && c.ground == ground && c.alt == alt && c.offset == offset &&
            c.speed == speed) {
            return &c;
        }
    }
    return nullptr;
}

std::string row_text(const Cell& c) {
    return c.mode + "," + c.ground + "," + std::to_string(static_cast<int>(c.alt)) + "," +
           std::to_string(static_cast<int>(c.offset)) + "," +
           std::to_string(static_cast<int>(c.speed)) + "," + (c.detected ? "1" : "0") + "," +
           (c.tracked ? "1" : "0") + "," + std::to_string(c.shots) + "," + (c.hit ? "1" : "0") +
           "," + (c.crashed ? "1" : "0") + "," + std::format("{:.3f}", c.first_shot_range) + "," +
           std::format("{:.3f}", c.first_detect_range);
}

constexpr const char* kGoldenHeader =
    "mode,ground,alt_m,offset_m,speed_mps,detected,tracked,shots,hit,crashed,"
    "first_shot_range_m,first_detect_range_m";

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 5) {
        std::fprintf(stderr,
                     "usage: viper_wpn_site_envelope <golden.csv> "
                     "[--record|--no-golden] [cell-filter]\n");
        return 2;
    }
    const std::filesystem::path golden = argv[1];
    bool record = false;
    bool no_golden = false;
    std::string filter;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--record") {
            record = true;
        } else if (arg == "--no-golden") {
            no_golden = true;
        } else if (filter.empty()) {
            filter = arg;  // substring of "mode,ground,alt,offset,speed"
        } else {
            std::fprintf(stderr, "site_envelope: duplicate filter '%s'\n", arg.c_str());
            return 2;
        }
    }
    if (record && no_golden) {
        std::fprintf(stderr, "site_envelope: --record and --no-golden together\n");
        return 2;
    }
    if (record && !filter.empty()) {
        std::fprintf(stderr,
                     "site_envelope: --record with a cell filter would truncate the golden\n");
        return 2;
    }
    const auto wanted = [&](const std::string& mode, const std::string& ground_name, double alt,
                            double offset, double speed) {
        if (filter.empty()) {
            return true;
        }
        const std::string name = mode + "," + ground_name + "," +
                                 std::to_string(static_cast<int>(alt)) + "," +
                                 std::to_string(static_cast<int>(offset)) + "," +
                                 std::to_string(static_cast<int>(speed));
        return name.find(filter) != std::string::npos;
    };
    const tg::DroneData drone_data =
        tg::DroneData::load(std::filesystem::path{VIPER_DATA_DIR} / "world");

    sim::FlatGround flat(0.0);
    RidgeGround ridge;
    HorizonGround horizon_ground;
    {
        const sim::geo::Geodetic g{sim::degrees(kLat), sim::degrees(kLon), sim::metres(1.5)};
        ridge.site_ecef_ = sim::geo::to_ecef(g);
        ridge.ned_ = sim::geo::ned_frame(g.latitude, g.longitude);
        horizon_ground.place(ridge.site_ecef_);
    }

    std::vector<Cell> cells;
    for (const double alt : {200.0, 600.0, 1500.0, 3000.0}) {
        for (const double offset : {0.0, 3000.0, 6000.0}) {
            for (const double speed : {150.0, 300.0}) {
                if (wanted("inbound", "flat", alt, offset, speed)) {
                    cells.push_back(
                        run_cell("inbound", "flat", flat, alt, offset, speed, drone_data));
                    std::fprintf(stderr, "inbound flat alt=%g offset=%g speed=%g done\n", alt,
                                 offset, speed);
                }
            }
        }
    }
    for (const double alt : {200.0, 600.0, 1500.0, 3000.0}) {
        for (const double offset : {0.0, 3000.0, 6000.0}) {
            for (const double speed : {150.0, 300.0}) {
                if (wanted("inbound", "ridge", alt, offset, speed)) {
                    cells.push_back(
                        run_cell("inbound", "ridge", ridge, alt, offset, speed, drone_data));
                    std::fprintf(stderr, "inbound ridge alt=%g offset=%g speed=%g done\n", alt,
                                 offset, speed);
                }
            }
        }
    }
    // Receding: spawn 12 km south, head north, away from the site,
    // with a head-on cell from the same spawn as the control. The
    // longer spawn puts both inside the launch zone at once, so the
    // first-shot ranges differ only through the target's motion.
    for (const double alt : {200.0, 1500.0}) {
        for (const double speed : {150.0, 300.0}) {
            if (wanted("receding", "flat", alt, 0.0, speed)) {
                cells.push_back(
                    run_cell("receding", "flat", flat, alt, 0.0, speed, drone_data, 3000.0));
                std::fprintf(stderr, "receding flat alt=%g speed=%g done\n", alt, speed);
            }
        }
    }
    for (const double alt : {200.0, 1500.0}) {
        if (wanted("inbound_far", "flat", alt, 0.0, 150.0)) {
            cells.push_back(
                run_cell("inbound_far", "flat", flat, alt, 0.0, 150.0, drone_data, 3000.0));
            std::fprintf(stderr, "inbound_far flat alt=%g done\n", alt);
        }
    }
    // A receding cell from 5 km: outside the fleeing target's launch
    // zone, where the head-on grid cells from 8 km engage.
    if (wanted("receding", "flat", 1500.0, 0.0, 150.0)) {
        cells.push_back(run_cell("receding", "flat", flat, 1500.0, 0.0, 150.0, drone_data, 5000.0));
        std::fprintf(stderr, "receding flat 1500 spawn 5000 done\n");
    }
    // Parallel to the ridge behind it, eastbound: at north 9 km
    // (past the far ramp, flat ground) low drones fly above ground
    // but stay masked; at north 7 km (on the plateau, 1200 m) a
    // 1500 m drone is masked from the ridge site but engaged from
    // the flat control at the same line.
    for (const double alt : {200.0, 600.0}) {
        if (wanted("parallel", "ridge", alt, 9000.0, 150.0)) {
            cells.push_back(run_cell("parallel", "ridge", ridge, alt, 9000.0, 150.0, drone_data));
            std::fprintf(stderr, "parallel ridge alt=%g done\n", alt);
        }
    }
    if (wanted("parallel", "ridge", 1500.0, 7000.0, 150.0)) {
        cells.push_back(run_cell("parallel", "ridge", ridge, 1500.0, 7000.0, 150.0, drone_data));
        std::fprintf(stderr, "parallel ridge alt=1500 done\n");
    }
    if (wanted("parallel", "flat", 1500.0, 7000.0, 150.0)) {
        cells.push_back(run_cell("parallel", "flat", flat, 1500.0, 7000.0, 150.0, drone_data));
        std::fprintf(stderr, "parallel flat alt=1500 done\n");
    }
    // Horizon: spawn beyond the horizon at 100 m (horizon inside the
    // radar range, so the horizon binds) and at 3000 m.
    for (const double alt : {100.0, 3000.0}) {
        if (wanted("horizon", "horizon", alt, 0.0, 300.0)) {
            cells.push_back(
                run_cell("horizon", "horizon", horizon_ground, alt, 0.0, 300.0, drone_data));
            std::fprintf(stderr, "horizon alt=%g done\n", alt);
        }
    }
    if (!filter.empty()) {
        // Fast iteration: print the matching cells and stop before the
        // golden comparison / envelope checks, which need the full grid.
        std::fprintf(stderr, "%s\n", kGoldenHeader);
        for (const Cell& c : cells) {
            std::fprintf(stderr, "%s\n", row_text(c).c_str());
        }
        return cells.empty() ? 2 : 0;
    }

    if (record) {
        std::ofstream out(golden, std::ios::binary | std::ios::trunc);
        if (!out) {
            std::fprintf(stderr, "cannot write %s\n", golden.string().c_str());
            return 2;
        }
        out << kGoldenHeader << '\n';
        for (const Cell& c : cells) {
            out << row_text(c) << '\n';
        }
    } else if (!no_golden) {
        std::ifstream in(golden);
        if (!in) {
            std::fprintf(stderr, "no golden at %s (run with --record)\n", golden.string().c_str());
            return 2;
        }
        std::vector<std::string> lines;
        std::string line;
        while (std::getline(in, line)) {
            lines.push_back(line);
        }
        bool ok = lines.size() == cells.size() + 1;
        if (ok) {
            ok = lines.front() == kGoldenHeader;
        }
        if (ok) {
            for (std::size_t i = 0; i < cells.size(); ++i) {
                if (lines[i + 1] != row_text(cells[i])) {
                    std::fprintf(stderr, "golden mismatch row %zu:\n  got      %s\n  expected %s\n",
                                 i + 1, row_text(cells[i]).c_str(), lines[i + 1].c_str());
                    ok = false;
                }
            }
        }
        if (!ok) {
            std::fprintf(stderr, "site_envelope: golden comparison failed\n");
            return 1;
        }
    }

    // Envelope checks.
    bool ok = true;
    const auto fail = [&](const std::string& msg) {
        std::fprintf(stderr, "site_envelope: %s\n", msg.c_str());
        ok = false;
    };
    const auto require = [&](const Cell* c, const char* what) {
        if (c == nullptr) {
            fail(std::string("missing cell: ") + what);
            return false;
        }
        return true;
    };
    for (const Cell& c : cells) {
        if (c.shots > 0 && (!c.detected || !c.tracked)) {
            fail("shot without detection and track");
        }
        if (c.crashed && c.shots > 0) {
            fail("crashed cell had shots: crash and kill are indistinguishable");
        }
    }
    // Horizon: a 200 m drone spawned 70 km out must be picked up only
    // inside its horizon, and a 3000 m drone inside a longer one. The
    // detection ranges must actually grow with altitude (a cell picked
    // at spawn would pass a fixed bound and prove nothing).
    const Cell* horizon_low = find_cell(cells, "horizon", "horizon", 100.0, 0.0, 300.0);
    if (require(horizon_low, "horizon 200")) {
        const Cell* low = horizon_low;
        // Chord horizon: the segment from the site (1.5 m) to the
        // drone (100 m) dips inside the sphere past
        // sqrt(4 * R * (h_site + h_drone)).
        const double horizon = 2.0 * std::sqrt(kEarthRadius * (100.0 + 1.5));
        if (!low->detected || low->first_detect_range <= 0.0 ||
            low->first_detect_range > horizon + 2000.0 ||
            low->first_detect_range >= kHorizonSpawn) {
            fail("horizon 100 m cell detected outside its horizon (or at spawn)");
        }
    }
    const Cell* horizon_high = find_cell(cells, "horizon", "horizon", 3000.0, 0.0, 300.0);
    if (horizon_low != nullptr && require(horizon_high, "horizon 3000")) {
        const Cell* low = horizon_low;
        const Cell* high = horizon_high;
        if (!high->detected || high->first_detect_range <= low->first_detect_range) {
            fail("horizon detection range does not grow with altitude");
        }
    }
    // Engaged range shrinks at low altitude: compare first shot ranges
    // head-on at the same speed, not spawn geometry.
    const Cell* inbound_low = find_cell(cells, "inbound", "flat", 200.0, 0.0, 150.0);
    const Cell* inbound_high = find_cell(cells, "inbound", "flat", 3000.0, 0.0, 150.0);
    if (inbound_low != nullptr && require(inbound_high, "inbound flat 3000/0/150")) {
        const Cell* low = inbound_low;
        const Cell* high = inbound_high;
        if (!(low->first_shot_range > 0.0 && high->first_shot_range > low->first_shot_range)) {
            fail("engaged range does not shrink at low altitude");
        }
    }
    // Engaged range shrinks for receding targets: a receding drone
    // spawned 5 km out is never shot at (the fleeing target's launch
    // zone is shorter), while the same drone spawned 3 km out is shot
    // at and the head-on grid cell from 8 km is shot at.
    {
        const Cell* close = nullptr;
        const Cell* far = nullptr;
        for (const Cell& c : cells) {
            if (c.mode == "receding" && c.ground == "flat" && c.alt == 1500.0 && c.speed == 150.0) {
                if (c.first_detect_range < 4000.0) {
                    close = &c;
                } else {
                    far = &c;
                }
            }
        }
        const Cell* head_on = find_cell(cells, "inbound", "flat", 1500.0, 0.0, 150.0);
        if (close == nullptr || far == nullptr || !require(head_on, "inbound flat 1500/0/150")) {
            fail("missing receding cells for the receding-range check");
        } else if (!(close->shots > 0 && far->shots == 0 && head_on->shots > 0)) {
            fail("engaged range does not shrink for receding targets");
        }
    }
    // Ridge-masked parallel passes: the drone flies behind the ridge
    // (above ground, LOS blocked) and must not be engaged, and must not
    // crash into the ridge; the flat control at the same line engages.
    bool any_parallel = false;
    for (const double alt : {200.0, 600.0}) {
        const Cell* masked = find_cell(cells, "parallel", "ridge", alt, 9000.0, 150.0);
        if (!require(masked, "parallel ridge")) {
            continue;
        }
        any_parallel = true;
        if (masked->shots > 0 || masked->detected || masked->crashed) {
            fail("ridge-masked parallel cell was engaged or crashed");
        }
    }
    const Cell* masked = find_cell(cells, "parallel", "ridge", 1500.0, 7000.0, 150.0);
    const Cell* control = find_cell(cells, "parallel", "flat", 1500.0, 7000.0, 150.0);
    if (require(masked, "parallel ridge 1500") && require(control, "parallel flat 1500")) {
        any_parallel = true;
        if (masked->shots > 0 || masked->detected || masked->crashed) {
            fail("ridge-masked parallel cell was engaged or crashed");
        }
        if (control->shots == 0) {
            fail("flat control parallel cell was not engaged");
        }
    }
    if (!any_parallel) {
        fail("no parallel cells: the ridge check would be vacuous");
    }
    // Reaction time: a receding drone spawned 3 km out at 300 m/s
    // opens range during acquire + reaction and is never shot at,
    // while the same spawn at 150 m/s is shot at.
    {
        const Cell* slow = find_cell(cells, "receding", "flat", 1500.0, 0.0, 150.0);
        const Cell* fast = find_cell(cells, "receding", "flat", 1500.0, 0.0, 300.0);
        if (slow != nullptr && fast != nullptr && !(slow->shots > 0 && fast->shots == 0)) {
            fail("receding pass faster than reaction time should get no shot");
        }
    }
    // A fast wide pass gets no shot where the slower pass at the same
    // geometry is shot at (the notch and launch zone close on it).
    for (const double alt : {200.0, 600.0, 1500.0, 3000.0}) {
        const Cell* slow = find_cell(cells, "inbound", "flat", alt, 6000.0, 150.0);
        const Cell* fast = find_cell(cells, "inbound", "flat", alt, 6000.0, 300.0);
        if (require(slow, "inbound flat 6000/150") && require(fast, "inbound flat 6000/300") &&
            !(slow->shots > 0 && fast->shots == 0)) {
            fail("fast wide pass should get no shot where the slow pass is shot at");
        }
    }
    return ok ? 0 : 1;
}
