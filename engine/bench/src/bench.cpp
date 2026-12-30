#include <viper/bench/bench.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <utility>

namespace viper::bench {

namespace {

std::vector<double> sorted(std::span<const double> values) {
    std::vector<double> v(values.begin(), values.end());
    std::sort(v.begin(), v.end());
    return v;
}

std::string_view trim(std::string_view s) {
    constexpr std::string_view kSpace = " \t\r";
    const std::size_t first = s.find_first_not_of(kSpace);
    if (first == std::string_view::npos) {
        return {};
    }
    return s.substr(first, s.find_last_not_of(kSpace) - first + 1);
}

bool valid_name(std::string_view name) {
    return !name.empty() && std::all_of(name.begin(), name.end(), [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
               c == '-' || c == '_';
    });
}

bool parse_double(std::string_view s, double& out) {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && ptr == s.data() + s.size();
}

std::optional<Camera> parse_camera_line(std::string_view line) {
    const std::size_t gap = line.find_first_of(" \t");
    if (gap == std::string_view::npos) {
        return std::nullopt;
    }
    Camera cam;
    cam.name = std::string{line.substr(0, gap)};
    if (!valid_name(cam.name)) {
        return std::nullopt;
    }
    std::string_view rest = trim(line.substr(gap));
    double* const fields[] = {&cam.lat_deg, &cam.lon_deg, &cam.altitude_ft, &cam.heading_deg,
                              &cam.speed_kt};
    for (std::size_t i = 0; i < std::size(fields); ++i) {
        const std::size_t comma = rest.find(',');
        const bool last = i + 1 == std::size(fields);
        if ((comma == std::string_view::npos) != last) {
            return std::nullopt;
        }
        if (!parse_double(rest.substr(0, comma), *fields[i])) {
            return std::nullopt;
        }
        rest.remove_prefix(last ? rest.size() : comma + 1);
    }
    const bool in_range = std::abs(cam.lat_deg) <= 90.0 && std::abs(cam.lon_deg) <= 180.0 &&
                          cam.heading_deg >= 0.0 && cam.heading_deg < 360.0 && cam.speed_kt >= 0.0;
    if (!in_range) {
        return std::nullopt;
    }
    return cam;
}

std::string num(double v) {
    return std::format("{:.4f}", v);
}

}  // namespace

double median(std::span<const double> values) {
    if (values.empty()) {
        return 0.0;
    }
    const std::vector<double> v = sorted(values);
    const std::size_t mid = v.size() / 2;
    return v.size() % 2 == 1 ? v[mid] : (v[mid - 1] + v[mid]) * 0.5;
}

double maximum(std::span<const double> values) {
    return values.empty() ? 0.0 : *std::max_element(values.begin(), values.end());
}

double minimum(std::span<const double> values) {
    return values.empty() ? 0.0 : *std::min_element(values.begin(), values.end());
}

double percentile(std::span<const double> values, double p) {
    if (values.empty()) {
        return 0.0;
    }
    const std::vector<double> v = sorted(values);
    const double rank = std::ceil(p / 100.0 * static_cast<double>(v.size()));
    const auto index = static_cast<std::size_t>(std::max(rank, 1.0)) - 1;
    return v[std::min(index, v.size() - 1)];
}

std::string Camera::air_text() const {
    return std::format("{},{},{},{},{}", lat_deg, lon_deg, altitude_ft, heading_deg, speed_kt);
}

std::optional<CameraSet> parse_cameras(std::string_view text) {
    CameraSet set;
    bool have_confirmed = false;
    while (!text.empty()) {
        const std::size_t eol = text.find('\n');
        const std::string_view line = trim(text.substr(0, eol));
        text.remove_prefix(eol == std::string_view::npos ? text.size() : eol + 1);
        if (line.empty() || line.front() == '#') {
            continue;
        }
        if (line.starts_with("confirmed:")) {
            const std::string_view v = trim(line.substr(std::string_view{"confirmed:"}.size()));
            if (have_confirmed || (v != "yes" && v != "no")) {
                return std::nullopt;
            }
            have_confirmed = true;
            set.confirmed = v == "yes";
            continue;
        }
        const std::optional<Camera> cam = parse_camera_line(line);
        const bool duplicate =
            cam && std::any_of(set.cameras.begin(), set.cameras.end(),
                               [&](const Camera& c) { return c.name == cam->name; });
        if (!cam || duplicate) {
            return std::nullopt;
        }
        set.cameras.push_back(*cam);
    }
    if (!have_confirmed) {
        return std::nullopt;
    }
    return set;
}

Camera sweep_camera(const Camera& from, const Camera& to, std::uint32_t frame,
                    std::uint32_t frames) {
    const double t =
        frames > 1 ? static_cast<double>(std::min(frame, frames - 1)) / (frames - 1) : 0.0;
    Camera c = from;
    c.lat_deg = std::lerp(from.lat_deg, to.lat_deg, t);
    c.lon_deg = std::lerp(from.lon_deg, to.lon_deg, t);
    c.altitude_ft = std::lerp(from.altitude_ft, to.altitude_ft, t);
    c.speed_kt = std::lerp(from.speed_kt, to.speed_kt, t);
    const double turn = std::remainder(to.heading_deg - from.heading_deg, 360.0);
    c.heading_deg = std::fmod(from.heading_deg + turn * t + 360.0, 360.0);
    return c;
}

std::vector<std::string> split_words(std::string_view line) {
    line = line.substr(0, line.find('#'));
    std::vector<std::string> words;
    line = trim(line);
    while (!line.empty()) {
        const std::string_view word = line.substr(0, line.find_first_of(" \t"));
        words.emplace_back(word);
        line = trim(line.substr(word.size()));
    }
    return words;
}

std::optional<std::vector<View>> parse_views(std::string_view text) {
    std::vector<View> views;
    while (!text.empty()) {
        const std::size_t eol = text.find('\n');
        std::vector<std::string> words = split_words(text.substr(0, eol));
        text.remove_prefix(eol == std::string_view::npos ? text.size() : eol + 1);
        if (words.empty()) {
            continue;
        }
        const std::string& name = words.front();
        const bool of_a_file = name.front() != '-' && name.front() != '.' &&
                               name.find_first_of("/\\:") == std::string::npos;
        const bool twice =
            std::any_of(views.begin(), views.end(), [&](const View& v) { return v.name == name; });
        if (!of_a_file || twice) {
            return std::nullopt;
        }
        views.push_back({name, {words.begin() + 1, words.end()}});
    }
    return views;
}

Phase RunSteps::finish_frame(bool terrain_idle) {
    const Phase was = phase_;
    switch (phase_) {
        case Phase::Settling:
            ++settle_frames_;
            idle_run_ = terrain_idle ? idle_run_ + 1 : 0;
            if (idle_run_ >= plan_.idle_frames) {
                phase_ = Phase::Warmup;
            } else if (settle_frames_ >= plan_.settle_limit) {
                phase_ = Phase::Failed;
            }
            break;
        case Phase::Warmup:
            if (++phase_frames_ >= plan_.warmup_frames) {
                phase_ = Phase::Sampling;
                phase_frames_ = 0;
            }
            break;
        case Phase::Sampling:
            if (!terrain_idle) {
                ++busy_frames_;
            }
            if (++phase_frames_ >= plan_.sample_frames) {
                phase_ = Phase::Done;
            }
            break;
        case Phase::Done:
        case Phase::Failed: break;
    }
    return was;
}

void FrameSamples::add_frame(std::span<const PassSample> passes, double span_ms) {
    double total = 0.0;
    for (const PassSample& p : passes) {
        auto it = std::find_if(passes_.begin(), passes_.end(),
                               [&](const PassSeries& s) { return s.name == p.name; });
        if (it == passes_.end()) {
            passes_.emplace_back();
            passes_.back().name = p.name;
            passes_.back().gpu_ms.assign(total_ms_.size(), 0.0);  // it did not run before
            it = passes_.end() - 1;
        }
        it->gpu_ms.push_back(p.gpu_ms);
        it->draws = p.draws;
        it->triangles = p.triangles;
        it->dispatch_groups = p.dispatch_groups;
        total += p.gpu_ms;
    }
    total_ms_.push_back(total);
    span_ms_.push_back(span_ms);
    unattributed_ms_.push_back(span_ms - total);
    for (PassSeries& series : passes_) {
        series.gpu_ms.resize(total_ms_.size(), 0.0);  // a pass that skipped this frame cost nothing
    }
}

std::string format_frame(std::uint64_t frame, const FrameRecord& record) {
    std::string r = std::format("{{\"frame\":{},\"span_ms\":", frame) + num(record.span_ms);
    r += ",\"passes\":[";
    bool first = true;
    // An array: a pass name can repeat (one tonemap pass per view).
    for (const PassSample& p : record.passes) {
        r += first ? "" : ",";
        first = false;
        r += "{\"name\":" + json_string(p.name) + ",\"ms\":" + num(p.gpu_ms) + "}";
    }
    r += std::format("],\"uploaded_this_frame\":{},\"shadow_updates\":{}",
                     record.uploaded_this_frame, record.shadow_updates);
    if (record.blocks_visible) {
        r += std::format(",\"blocks_visible\":{}", *record.blocks_visible);
    }
    r += '}';
    return r;
}

double LateFrames::mean_interval_ms() const noexcept {
    return frames_ < 2
               ? 0.0
               : static_cast<double>(previous_.value_or(first_) - first_) * 1e-6 / (frames_ - 1);
}

bool LateFrames::on_frame(std::int64_t display_time_ns, std::int64_t claimed_ns) {
    const std::optional<std::int64_t> previous = std::exchange(previous_, display_time_ns);
    ++frames_;
    if (!previous) {
        first_ = display_time_ns;
    }
    if (claimed_ns <= 0) {
        return false;
    }
    claimed_ns_ = claimed_ns_ == 0 ? claimed_ns : std::min(claimed_ns_, claimed_ns);
    given_ = std::max<std::int64_t>((claimed_ns + claimed_ns_ / 2) / claimed_ns_, 1);
    if (measured_ < kEnough) {
        period_ns_ = claimed_ns_;
    }
    if (!previous) {
        return false;
    }
    const std::int64_t gap = display_time_ns - *previous;
    steps_[measured_++ % steps_.size()] = gap / given_;
    if (measured_ >= kEnough) {
        // The median: a frame that is late without the runtime's leave took two periods for one.
        std::array<std::int64_t, std::tuple_size_v<decltype(steps_)>> sorted = steps_;
        const auto end =
            sorted.begin() + static_cast<std::ptrdiff_t>(std::min(measured_, sorted.size()));
        const auto middle = sorted.begin() + (end - sorted.begin()) / 2;
        std::nth_element(sorted.begin(), middle, end);
        period_ns_ = std::max<std::int64_t>(*middle, 1);
    }
    const bool late = gap * 2 > period_ns_ * 3;
    const auto missed =
        late ? static_cast<std::uint32_t>((gap + period_ns_ / 2) / period_ns_) - 1 : 0U;
    late_ += late ? 1 : 0;
    missed_ += missed;
    constexpr std::int64_t kLately = 10'000'000'000;
    lately_.push_back({display_time_ns, missed});
    while (lately_.front().at_ns < display_time_ns - kLately) {
        lately_.pop_front();
    }
    return late;
}

double LateFrames::missed_share() const noexcept {
    return frames_ == 0 ? 0.0
                        : static_cast<double>(missed_) / (static_cast<double>(frames_) + missed_);
}

double LateFrames::missed_lately() const noexcept {
    std::uint32_t missed = 0;
    for (const Shown& s : lately_) {
        missed += s.missed;
    }
    const std::size_t all = lately_.size() + missed;
    return all == 0 ? 0.0 : static_cast<double>(missed) / static_cast<double>(all);
}

std::string LateFrames::rate_text() const {
    if (period_ns_ == 0) {
        return {};
    }
    const double real = 1e9 / static_cast<double>(period_ns_);
    const double claimed = 1e9 / static_cast<double>(claimed_ns_);
    return std::abs(claimed - real) < 0.02 * real
               ? std::format("{:.1f} Hz", real)
               : std::format("{:.1f} Hz (the runtime says {:.1f})", real, claimed);
}

void LateFrameLog::mark(VrStage stage, std::uint64_t now_ns) {
    if (last_mark_ns_ != 0) {
        current_.ms[static_cast<std::size_t>(stage)] +=
            static_cast<double>(now_ns - last_mark_ns_) * 1e-6;
    }
    last_mark_ns_ = now_ns;
    if (stage == VrStage::Wait) {
        waited_ns_ = now_ns;
    }
}

std::string LateFrameLog::stages(std::uint64_t last) const {
    std::string r;
    for (std::uint64_t f = last - 2; f <= last; ++f) {
        const Entry& e = entries_[f % kKept];
        r += std::format(
            " [other {:.1f} wait {:.1f} fence {:.1f} build {:.1f} images {:.1f} submit {:.1f} "
            "hand-over {:.1f} | gpu {:.1f} | ahead {:.1f}]",
            e.ms[0], e.ms[1], e.ms[2], e.ms[3], e.ms[4], e.ms[5], e.ms[6], e.gpu_ms, e.ahead_ms);
    }
    return r;
}

std::string LateFrameLog::recent() const {
    return frame_ < gpu_delay_ + 3U ? std::string{} : stages(frame_ - 1 - gpu_delay_);
}

std::optional<std::string> LateFrameLog::follow_lead(double ahead_ms) {
    if (std::abs(ahead_ms - new_lead_ms_) > kSameLeadMs) {
        new_lead_ms_ = ahead_ms;
        new_lead_frames_ = 0;
    }
    if (++new_lead_frames_ != kSteadyFrames) {
        return std::nullopt;
    }
    const std::optional<double> old = std::exchange(lead_ms_, new_lead_ms_);
    if (!old) {
        return std::format("frames start {:.1f} ms before their display", new_lead_ms_);
    }
    if (std::abs(new_lead_ms_ - *old) <= kSameLeadMs) {
        return std::nullopt;
    }
    return std::format(
        "frames now start {:.1f} ms before their display, {:.1f} until {} frames ago", new_lead_ms_,
        *old, kSteadyFrames);
}

std::vector<std::string> LateFrameLog::finish(std::int64_t display_ns, std::int64_t period_ns,
                                              double gpu_ms) {
    current_.ahead_ms =
        static_cast<double>(display_ns - static_cast<std::int64_t>(waited_ns_)) * 1e-6;
    entries_[frame_ % kKept] = current_;
    if (frame_ >= gpu_delay_) {
        entries_[(frame_ - gpu_delay_) % kKept].gpu_ms = gpu_ms;
    }
    const bool late = late_.on_frame(display_ns, period_ns);
    if (late && !was_late_ && !reported_ && frame_ >= 2) {
        reported_ = frame_;
    }
    was_late_ = late;
    std::vector<std::string> reports;
    if (reported_ && frame_ == *reported_ + gpu_delay_) {
        reports.push_back(std::format("late frame {} ({} so far); ms, the late one last:{}",
                                      *reported_, late_.late(), stages(*reported_)));
        reported_.reset();
    }
    const std::int64_t before = std::exchange(given_, late_.periods_given());
    if (before != 0 && given_ != before) {
        const double each = static_cast<double>(given_ * late_.period_ns()) * 1e-6;
        reports.push_back(
            given_ > 1 ? std::format("a frame only every {:.1f} ms from here ({} periods); gpu "
                                     "{:.1f} ms",
                                     each, given_, gpu_ms)
                       : std::format("a frame every {:.1f} ms again; gpu {:.1f} ms", each, gpu_ms));
    }
    if (auto lead = follow_lead(current_.ahead_ms)) {
        reports.push_back(std::move(*lead));
    }
    current_ = {};
    ++frame_;
    return reports;
}

void FlightRecorder::add(FlownFrame now, FrameRecord record) {
    entries_[added_ % kKept] = {std::move(now), {}};
    if (added_ >= gpu_delay_) {
        entries_[(added_ - gpu_delay_) % kKept].record = std::move(record);
    }
    ++added_;
}

void FlightRecorder::keep() {
    next_ = std::max(next_, added_ > kBefore ? added_ - kBefore : 0);
    until_ = added_ + kAfter;
}

std::vector<std::string> FlightRecorder::due() {
    const std::uint64_t known = added_ > gpu_delay_ ? added_ - gpu_delay_ : 0;
    std::vector<std::string> lines;
    for (; next_ < std::min(until_, known) && lines.size() < kAtOnce; ++next_) {
        const Entry& e = entries_[next_ % kKept];
        std::string line = format_frame(e.flown.frame, e.record);
        line.pop_back();
        line += ",\"at_s\":" + num(e.flown.at_s) +
                std::format(",\"missed\":{},\"seen\":", e.flown.missed) +
                json_string(e.flown.seen) + "}";
        lines.push_back(std::move(line));
    }
    return lines;
}

std::string json_string(std::string_view text) {
    std::string out = "\"";
    for (const char c : text) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\t': out += "\\t"; break;
            case '\r': out += "\\r"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    out += std::format("\\u{:04x}", static_cast<unsigned>(c));
                } else {
                    out += c;
                }
        }
    }
    out += '"';
    return out;
}

std::string driver_version_text(std::uint32_t vendor_id, std::uint32_t raw) {
    constexpr std::uint32_t kNvidia = 0x10DE;
    if (vendor_id == kNvidia) {
        return std::format("{}.{}.{}.{}", (raw >> 22) & 0x3FF, (raw >> 14) & 0xFF,
                           (raw >> 6) & 0xFF, raw & 0x3F);
    }
    return std::format("{:#x}", raw);
}

namespace {

std::string stat_object(std::span<const double> values, bool with_min = false) {
    std::string s = "{\"median_ms\":" + num(median(values)) +
                    ",\"p95_ms\":" + num(percentile(values, kHighPercentile)) +
                    ",\"p99_ms\":" + num(percentile(values, kTailPercentile)) +
                    ",\"max_ms\":" + num(maximum(values));
    if (with_min) {
        s += ",\"min_ms\":" + num(minimum(values));
    }
    return s + "}";
}

std::string counts(std::span<const std::uint32_t> values) {
    std::string s = "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
        s += std::format("{}{}", i == 0 ? "" : ",", values[i]);
    }
    return s + "]";
}

// The stress object's "shadows" member.
std::string shadow_object(const ShadowInfo& sh) {
    return std::format(",\"shadows\":{{\"trees\":{},\"freeze\":{},\"size\":{},\"levels\":{}",
                       sh.trees, sh.freeze, sh.size, sh.levels) +
           ",\"strength\":" + num(sh.strength) + ",\"far_texels\":" + num(sh.far_texels) +
           std::format(",\"view_cull\":{}", sh.view_cull) +
           ",\"sun_elevation_deg\":" + num(sh.sun_elevation_deg) +
           ",\"format\":" + json_string(sh.format) +
           ",\"block_casters\":" + counts(sh.block_casters) +
           ",\"tree_casters\":" + counts(sh.tree_casters) + "}";
}

}  // namespace

std::string format_row(const RunInfo& info, const FrameSamples& samples) {
    const std::vector<double>& total = samples.total_ms();
    std::string r = "{\"schema\":1";
    r += ",\"commit\":" + json_string(info.commit);
    r += ",\"gpu\":" + json_string(info.gpu);
    r += ",\"driver\":" + json_string(info.driver);
    r += ",\"theatre\":" + json_string(info.theatre);
    r += std::string{",\"mode\":"} + (info.vr ? "\"vr\"" : "\"flat\"");
    r += std::string{",\"validation\":"} + (info.validation ? "true" : "false");
    r += ",\"camera\":{\"name\":" + json_string(info.camera.name) +
         ",\"air\":" + json_string(info.camera.air_text()) +
         ",\"confirmed\":" + (info.cameras_confirmed ? "true" : "false") + "}";
    if (info.sweep_to) {
        r += ",\"sweep\":{\"from\":{\"name\":" + json_string(info.camera.name) +
             ",\"air\":" + json_string(info.camera.air_text()) +
             "},\"to\":{\"name\":" + json_string(info.sweep_to->name) +
             ",\"air\":" + json_string(info.sweep_to->air_text()) +
             std::format("}},\"frames\":{}}}", samples.frames());
    }
    r += std::format(
        ",\"resolution\":{{\"width\":{},\"height\":{},\"views\":{},\"msaa\":{},\"render_scale\":{}}"
        "}",
        info.width, info.height, info.views, info.msaa, num(info.render_scale));
    r += ",\"fixed\":{\"exposure_ev100\":" + num(info.exposure_ev100) +
         ",\"utc_days_j2000\":" + std::format("{:.6f}", info.utc_days) +
         ",\"sim\":" + (info.sim_paused ? "\"paused\"" : "\"running\"") +
         ",\"vsync\":" + (info.vsync ? "true" : "false") + "}";
    r += std::format(
        ",\"run\":{{\"settle_frames\":{},\"warmup_frames\":{},\"frames\":{},"
        "\"busy_frames\":{},\"untimed_frames\":{}}}",
        info.settle_frames, info.warmup_frames, samples.frames(), info.busy_frames,
        info.untimed_frames);
    r += ",\"total\":" + stat_object(total);
    r += ",\"span_ms\":" + stat_object(samples.span_ms());
    // Unattributed is <= 0 by construction (clamped pass differences sum to
    // at least the span); its minimum is the anomaly tail, the largest
    // double-count, so the object also carries min_ms.
    r += ",\"unattributed_ms\":" + stat_object(samples.unattributed_ms(), true);
    r += ",\"passes\":[";
    bool first = true;
    for (const PassSeries& p : samples.passes()) {
        r += first ? "" : ",";
        first = false;
        r += "{\"name\":" + json_string(p.name) + ",\"median_ms\":" + num(median(p.gpu_ms)) +
             ",\"p95_ms\":" + num(percentile(p.gpu_ms, kHighPercentile)) +
             ",\"p99_ms\":" + num(percentile(p.gpu_ms, kTailPercentile)) +
             ",\"max_ms\":" + num(maximum(p.gpu_ms)) +
             std::format(",\"draws\":{},\"triangles\":{},\"dispatch_groups\":{}}}", p.draws,
                         p.triangles, p.dispatch_groups);
    }
    r += ']';
    r += std::format(",\"terrain\":{{\"drawn\":{},\"resident\":{},\"pending\":{}",
                     info.terrain.drawn, info.terrain.resident, info.terrain.pending) +
         ",\"lod_pixels\":" + num(info.terrain.lod_pixels) +
         ",\"range_cells\":" + num(info.terrain.range_cells) +
         ",\"mesh\":" + json_string(info.terrain.mesh) +
         ",\"mesh_pixels\":" + num(info.terrain.mesh_pixels) +
         std::format(",\"triangles\":{}}}", info.terrain.triangles);
    r += std::format(",\"validation_messages\":{{\"warnings\":{},\"errors\":{}}}",
                     info.validation_warnings, info.validation_errors);
    if (info.stress) {
        const StressInfo& st = *info.stress;
        r += ",\"stress\":{\"scene\":" + json_string(st.scene) +
             ",\"scene_hash\":" + json_string(st.scene_hash) +
             std::format(",\"buildings\":{},\"ribbon_chunks\":{},\"trees\":{}", st.buildings,
                         st.ribbon_chunks, st.trees) +
             ",\"tree_distance_m\":" + num(st.tree_distance_m) +
             ",\"min_pixels\":" + num(st.min_pixels) +
             ",\"tree_far_pixels\":" + num(st.tree_far_pixels) +
             std::format(
                 ",\"blocks_visible\":{},\"instanced_visible\":{},\"instanced_far\":{},"
                 "\"indirect_count\":{}",
                 st.blocks_visible, st.instanced_visible, st.instanced_far,
                 st.indirect_count ? "true" : "false");
        if (st.shadows) {
            r += shadow_object(*st.shadows);
        }
        r += '}';
    }
    if (info.clouds) {
        r +=
            ",\"clouds\":{\"quality\":" + json_string(info.clouds->quality) +
            ",\"march_scale\":" + num(info.clouds->march_scale) +
            std::format(",\"max_samples\":{}", info.clouds->max_samples) +
            ",\"sky\":" + json_string(info.clouds->sky) +
            std::format(",\"march_width\":{},\"march_height\":{}", info.clouds->march_width,
                        info.clouds->march_height) +
            (info.clouds->rays.empty() ? "}" : ",\"rays\":" + json_string(info.clouds->rays) + "}");
    }
    if (!info.counts.empty()) {
        r += ",\"counts\":[";
        for (const CountInfo& c : info.counts) {
            r += (r.back() == '[' ? "{\"name\":" : ",{\"name\":") + json_string(c.name) +
                 std::format(",\"triangles\":{},\"in_view\":{},\"pixels\":{}}}", c.triangles,
                             c.in_view, c.pixels);
        }
        r += ']';
    }
    if (info.memory) {
        r += std::format(",\"memory\":{{\"used_mb\":{},\"least_left_mb\":{}}}",
                         info.memory->used_mb, info.memory->least_left_mb);
    }
    if (info.vr) {
        r += ",\"vr\":{\"target_hz\":" + num(info.vr->target_hz) +
             ",\"eye_mask\":" + (info.vr->eye_mask ? "true" : "false") +
             ",\"runtime_period_ms\":" + num(info.vr->runtime_period_ms) +
             std::format(",\"frames\":{},\"late_frames\":{},\"missed_periods\":{}", info.vr->frames,
                         info.vr->late_frames, info.vr->missed_periods) +
             ",\"frame_interval_ms\":" + num(info.vr->frame_interval_ms) + "}";
    }
    r += '}';
    return r;
}

}  // namespace viper::bench
