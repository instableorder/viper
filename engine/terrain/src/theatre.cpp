#include "json_lite.hpp"

#include <viper/core/binary_io.hpp>
#include <viper/core/log.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string_view>

namespace viper::terrain {

double GeoidGrid::undulation(double lat_deg, double lon_deg) const noexcept {
    if (rows < 2 || cols < 2) {
        return 0.0;
    }
    double r = (north - lat_deg) / step;
    double c = (lon_deg - west) / step;
    const double rmax = static_cast<double>(rows) - 1.000001;
    const double cmax = static_cast<double>(cols) - 1.000001;
    r = std::clamp(r, 0.0, rmax);
    c = std::clamp(c, 0.0, cmax);
    const double fi = std::floor(r);
    const double fj = std::floor(c);
    const auto i = static_cast<std::size_t>(fi);
    const auto j = static_cast<std::size_t>(fj);
    const double fr = r - fi;
    const double fc = c - fj;
    const auto at = [&](std::size_t a, std::size_t b) {
        return static_cast<double>(values[a * cols + b]);
    };
    const double top = at(i, j) + fc * (at(i, j + 1) - at(i, j));
    const double bot = at(i + 1, j) + fc * (at(i + 1, j + 1) - at(i + 1, j));
    return top + fr * (bot - top);
}

namespace {

bool read_geoid(const std::filesystem::path& p, GeoidGrid& g, std::string& error) {
    std::vector<std::uint8_t> bytes;
    if (!core::read_file(p, bytes)) {
        error = "cannot read " + p.string();
        return false;
    }
    core::ByteReader r(bytes);
    const auto magic = r.get_bytes(4);
    if (magic.size() != 4 || magic[0] != 'V' || magic[1] != 'G' || magic[2] != 'D' ||
        magic[3] != '1') {
        error = p.string() + " is not a VGD1 geoid grid";
        return false;
    }
    g.north = r.get<double>();
    g.west = r.get<double>();
    g.step = r.get<double>();
    g.rows = r.get<std::uint32_t>();
    g.cols = r.get<std::uint32_t>();
    if (!r.ok() || g.rows < 2 || g.cols < 2 || g.rows > 100000 || g.cols > 100000 ||
        !(g.step > 0.0)) {
        error = p.string() + ": bad geoid header";
        return false;
    }
    g.values.resize(static_cast<std::size_t>(g.rows) * g.cols);
    for (auto& v : g.values) {
        v = r.get<float>();
    }
    if (!r.ok()) {
        error = p.string() + ": truncated geoid grid";
        return false;
    }
    return true;
}

// Runways from manifest.json. A theatre without a manifest or runways is
// valid: the runways are then whatever the stored heights say.
std::vector<RunwayInfo> read_runways(const std::filesystem::path& p) {
    std::vector<RunwayInfo> out;
    std::ifstream in(p, std::ios::binary);
    if (!in) {
        return out;
    }
    const std::string text{std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
    json::Value root;
    json::Parser parser{text};
    if (!parser.parse(root)) {
        VIPER_LOG_WARN("terrain", "{}: {}; runway surfaces not used", p.string(), parser.error());
        return out;
    }
    const json::Value* list = root.find("runways");
    if (list == nullptr || !list->is_array()) {
        return out;
    }
    const auto pair = [](const json::Value* v, double (&dst)[2]) {
        if (v == nullptr || !v->is_array() || v->array.size() != 2 || !v->array[0].is_number() ||
            !v->array[1].is_number()) {
            return false;
        }
        dst[0] = v->array[0].number;
        dst[1] = v->array[1].number;
        return true;
    };
    const auto num = [](const json::Value* v, double& dst) {
        if (v != nullptr && v->is_number()) {
            dst = v->number;
        }
    };
    for (const json::Value& r : list->array) {
        RunwayInfo rw;
        if (!pair(r.find("lat"), rw.lat) || !pair(r.find("lon"), rw.lon) ||
            !pair(r.find("elev_ft"), rw.elev_ft) || r.find("width_ft") == nullptr ||
            !r.find("width_ft")->is_number()) {
            VIPER_LOG_WARN("terrain", "{}: skipping a runway with missing fields", p.string());
            continue;
        }
        if (const json::Value* a = r.find("airport"); a != nullptr) {
            rw.airport = a->string;
        }
        if (const json::Value* id = r.find("ident"); id != nullptr) {
            rw.ident = id->string;
        }
        num(r.find("width_ft"), rw.width_ft);
        num(r.find("shoulder_m"), rw.shoulder_m);
        num(r.find("overrun_m"), rw.overrun_m);
        num(r.find("blend_m"), rw.blend_m);
        out.push_back(std::move(rw));
    }
    return out;
}

}  // namespace

bool Theatre::open(const std::filesystem::path& dir, std::string& error) {
    dir_ = dir;
    std::ifstream in(dir / "theatre.vtx");
    if (!in) {
        error = "no theatre.vtx in " + dir.string();
        return false;
    }
    std::string line;
    bool header = false;
    bool have_bounds = false;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream ls(line);
        std::string word;
        ls >> word;
        if (word == "viper-theatre") {
            int v = 0;
            ls >> v;
            if (v != 1 && v != 2) {
                error = "unsupported theatre format version " + std::to_string(v);
                return false;
            }
            format_ = v;
            header = true;
        } else if (word == "image_codec") {
            std::string codec;
            ls >> codec;
            if (codec != "bc7" && codec != "jpeg") {
                error = "unsupported imagery codec " + codec;
                return false;
            }
            image_bc7_ = codec == "bc7";
        } else if (word == "name") {
            ls >> name_;
        } else if (word == "bounds") {
            ls >> south_ >> north_ >> west_ >> east_;
            have_bounds = !ls.fail();
        } else if (word == "sim_level") {
            ls >> sim_level_;
        } else if (word == "height_range") {
            ls >> min_height_ >> max_height_;
        } else if (word == "geoid") {
            std::string file;
            ls >> file;
            if (!read_geoid(dir / file, geoid_, error)) {
                return false;
            }
        } else if (word == "backdrop") {
            std::string file;
            ls >> file;
            if (!read_backdrop(dir / file, backdrop_, error)) {
                return false;
            }
        } else if (word == "height" || word == "image") {
            TileRect r;
            ls >> r.z >> r.x0 >> r.y0 >> r.x1 >> r.y1;
            if (ls.fail()) {
                error = "bad tile range: " + line;
                return false;
            }
            (word == "height" ? heights_ : images_).push_back(r);
        } else if (word == "source") {
            SourceInfo s;
            ls >> s.id;
            std::string rest;
            std::getline(ls, rest);
            const auto a = rest.find(" | ");
            const auto b = rest.find(" | ", a == std::string::npos ? 0 : a + 3);
            const auto trim = [](const std::string& t) {
                const auto f = t.find_first_not_of(' ');
                return f == std::string::npos ? std::string{} : t.substr(f);
            };
            s.title = trim(rest.substr(0, a));
            if (a != std::string::npos) {
                s.url = rest.substr(a + 3, b == std::string::npos ? std::string::npos : b - a - 3);
            }
            if (b != std::string::npos) {
                s.licence = rest.substr(b + 3);
            }
            sources_.push_back(std::move(s));
        }
    }
    if (image_bc7_ && format_ < 2) {
        error = "BC7 imagery needs theatre format 2";
        return false;
    }
    if (!header || !have_bounds || sim_level_ <= 0 || heights_.empty()) {
        error = "incomplete theatre index in " + dir.string();
        return false;
    }
    for (const auto& r : heights_) {
        const int z = static_cast<int>(r.z);
        if (z >= sim_level_ &&
            std::find(sim_levels_.begin(), sim_levels_.end(), z) == sim_levels_.end()) {
            sim_levels_.push_back(z);
        }
    }
    std::sort(sim_levels_.begin(), sim_levels_.end(), std::greater<>());
    for (auto& v : rects_by_level_) {
        v.clear();
    }
    for (const auto& r : heights_) {
        if (r.z < rects_by_level_.size()) {
            rects_by_level_[r.z].push_back(&r);
        }
    }
    runways_ = read_runways(dir / "manifest.json");
    VIPER_LOG_INFO(
        "terrain",
        "theatre '{}' at {} (format {}): sim level {}, {} levels, {} sources, {} runways", name_,
        dir.string(), format_, sim_level_, heights_.size(), sources_.size(), runways_.size());
    return true;
}

bool Theatre::has_height_tile(const TileKey& k) const noexcept {
    const auto rects = height_rects(static_cast<int>(k.z));
    return std::any_of(rects.begin(), rects.end(),
                       [&](const TileRect* r) { return r->contains(k); });
}

namespace {

std::size_t recent_slot(const TileKey& k, std::size_t n) noexcept {
    const std::uint64_t h = (std::uint64_t{k.x} * 0x9e3779b97f4a7c15ULL) ^
                            (std::uint64_t{k.y} * 0xc2b2ae3d27d4eb4fULL) ^ std::uint64_t{k.z};
    return static_cast<std::size_t>((h ^ (h >> 29U)) & (n - 1));
}

}  // namespace

const HeightTile* Theatre::height_tile(const TileKey& k) const {
    if (k.z >= last_.size()) {
        return nullptr;
    }
    const HeightTile*& last = last_[k.z];
    if (last != nullptr && last->key == k) {
        return last;
    }
    if (!has_height_tile(k)) {
        return nullptr;  // before the map: finer levels are absent over most of a theatre
    }
    Recent& recent = recent_[recent_slot(k, kRecent)];
    if (recent.entry != nullptr && recent.key == k) {
        recent.entry->last_use = ++clock_;
        last = recent.entry->tile.get();
        return last;
    }
    auto it = cache_.find(k);
    if (it == cache_.end()) {
        evict();
        Entry e;
        std::vector<std::uint8_t> bytes;
        std::string where;
        std::string err;
        auto tile = std::make_unique<HeightTile>();
        if (!tile_bytes("height", ".vht", k, bytes, where)) {
            VIPER_LOG_ERROR("terrain", "cannot read {}", where);
        } else if (!decode_tile(bytes, *tile, err)) {
            VIPER_LOG_ERROR("terrain", "{}: {}", where, err);
        } else if (!(tile->key == k)) {
            VIPER_LOG_ERROR("terrain", "{}: tile key does not match its place", where);
        } else {
            e.tile = std::move(tile);
            ++loads_;
        }
        it = cache_.emplace(k, std::move(e)).first;
    }
    it->second.last_use = ++clock_;
    recent = {k, &it->second};
    last = it->second.tile.get();
    return last;
}

bool Theatre::tile_bytes(const char* kind, const char* ext, const TileKey& k,
                         std::vector<std::uint8_t>& out, std::string& where) const {
    if (format_ == 1) {
        const auto path =
            dir_ / kind / std::to_string(k.z) / std::to_string(k.x) / (std::to_string(k.y) + ext);
        where = path.string();
        return core::read_file(path, out) && !out.empty();
    }
    auto& packs = std::string_view{kind} == "height" ? height_packs_ : image_packs_;
    auto it = packs.find(k.z);
    if (it == packs.end()) {
        const auto path = dir_ / kind / (std::to_string(k.z) + ".vpk");
        auto pack = std::make_unique<PackFile>();
        std::string err;
        if (!pack->open(path, err) || pack->level() != k.z) {
            // Imagery may be absent at a level; heights listed in the index
            // must not be.
            if (std::string_view{kind} == "height" || std::filesystem::exists(path)) {
                VIPER_LOG_ERROR("terrain", "{}",
                                err.empty() ? path.string() + ": wrong level" : err);
            }
            pack.reset();
        }
        it = packs.emplace(k.z, std::move(pack)).first;
    }
    where = (dir_ / kind / (std::to_string(k.z) + ".vpk")).string() + " tile " +
            std::to_string(k.x) + "," + std::to_string(k.y);
    return it->second != nullptr && it->second->read(k.x, k.y, out);
}

bool Theatre::image_bytes(const TileKey& k, std::vector<std::uint8_t>& out) const {
    std::string where;
    return tile_bytes("image", image_bc7_ ? ".vbc" : ".jpg", k, out, where);
}

void Theatre::evict() const {
    if (cache_.size() < capacity_) {
        return;
    }
    // Drop the least recently used quarter in one pass.
    std::vector<std::uint64_t> uses;
    uses.reserve(cache_.size());
    for (const auto& [k, e] : cache_) {
        uses.push_back(e.last_use);
    }
    auto nth = uses.begin() + static_cast<std::ptrdiff_t>(uses.size() / 4);
    std::nth_element(uses.begin(), nth, uses.end());
    const std::uint64_t cut = *nth;
    recent_.fill({});
    for (auto it = cache_.begin(); it != cache_.end();) {
        if (it->second.last_use <= cut) {
            for (auto& l : last_) {
                if (l == it->second.tile.get()) {
                    l = nullptr;
                }
            }
            it = cache_.erase(it);
        } else {
            ++it;
        }
    }
}

}  // namespace viper::terrain
