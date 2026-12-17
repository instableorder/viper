#include <viper/fm/f16_data.hpp>

#include <algorithm>
#include <fstream>
#include <string>
#include <vector>

namespace viper::fm {
namespace {

constexpr std::uint64_t kFnvOffset = 14695981039346656037ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

void mix(std::uint64_t& h, unsigned char byte) noexcept {
    h ^= byte;
    h *= kFnvPrime;
}

std::uint64_t fingerprint_of(const std::filesystem::path& data_fm) {
    namespace fs = std::filesystem;
    std::vector<fs::path> files;
    for (const auto& e : fs::recursive_directory_iterator(data_fm)) {
        if (e.is_regular_file() && e.path().extension() == ".csv") {
            files.push_back(e.path());
        }
    }
    // Sorted by the path relative to data_fm with '/' separators, so the
    // order and the hashed names are the same on every platform.
    std::vector<std::pair<std::string, fs::path>> named;
    named.reserve(files.size());
    for (const auto& p : files) {
        named.emplace_back(fs::relative(p, data_fm).generic_string(), p);
    }
    std::sort(named.begin(), named.end());
    std::uint64_t h = kFnvOffset;
    for (const auto& [name, path] : named) {
        for (const char ch : name) {
            mix(h, static_cast<unsigned char>(ch));
        }
        mix(h, 0);
        std::ifstream in(path, std::ios::binary);
        char buf[4096];
        while (in) {
            in.read(buf, sizeof buf);
            const std::streamsize n = in.gcount();
            for (std::streamsize i = 0; i < n; ++i) {
                if (buf[i] != '\r') {  // a Windows checkout may have CRLF
                    mix(h, static_cast<unsigned char>(buf[i]));
                }
            }
        }
        mix(h, 0);
    }
    return h;
}

}  // namespace

std::shared_ptr<const F16Data> F16Data::load(const std::filesystem::path& data_fm) {
    auto d = std::make_shared<F16Data>();
    d->aero = std::make_shared<const F16Aero>(data_fm);
    d->flcs = std::make_shared<const F16FlcsData>(data_fm);
    d->engine = std::make_shared<const F16EngineData>(data_fm);

    const auto est = data_fm / "estimated";
    const auto gear = load_constants(est / "f16_gear.csv");
    const double nose_x = constant(gear, "nose_x");
    const double main_x = constant(gear, "main_x");
    const double main_y = constant(gear, "main_y");
    const double z = constant(gear, "gear_z");
    F16GearData& g = d->gear;
    g.wheels[0] = {nose_x, 0.0, z, constant(gear, "nose_k"), constant(gear, "nose_c"), false, true};
    g.wheels[1] = {main_x, -main_y, z, constant(gear, "main_k"), constant(gear, "main_c"),
                   true,   false};
    g.wheels[2] = {main_x, main_y, z, constant(gear, "main_k"), constant(gear, "main_c"),
                   true,   false};
    g.stroke = constant(gear, "stroke");
    g.mu_roll = constant(gear, "mu_roll");
    g.mu_brake = constant(gear, "mu_brake");
    g.mu_side = constant(gear, "mu_side");
    g.slip = constant(gear, "slip_speed");
    g.nws_max = constant(gear, "nws_max");
    g.transit = constant(gear, "transit_time");

    const auto mass = load_constants(est / "f16_block50_mass.csv");
    F16MassData& m = d->mass;
    m.empty_mass = constant(mass, "empty_mass") + constant(mass, "pilot_and_gear");
    m.fuel_max = constant(mass, "internal_fuel");
    m.ref_mass = constant(mass, "inertia_ref_mass");
    m.cg_full = constant(mass, "cg_full_fuel");
    m.cg_empty = constant(mass, "cg_no_fuel");
    const auto t1 = load_constants(data_fm / "tp1538" / "table1_mass_geometry.csv");
    m.ixx = constant(t1, "Ixx");
    m.iyy = constant(t1, "Iyy");
    m.izz = constant(t1, "Izz");
    m.ixz = constant(t1, "Ixz");

    d->stores = F16StoresData(data_fm);

    d->fingerprint = fingerprint_of(data_fm);
    return d;
}

}  // namespace viper::fm
