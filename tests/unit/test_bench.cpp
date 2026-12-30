// Benchmark harness logic (PR 0): percentile math, the camera list, the
// frame-count run steps, the XR late-frame counter and the result row.
#include "test_harness.hpp"

#include <viper/bench/bench.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <span>
#include <sstream>
#include <string>
#include <string_view>

using namespace viper::bench;

namespace {

bool near(double a, double b) {
    return std::abs(a - b) < 1e-9;
}

bool contains(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

}  // namespace

VIPER_TEST("bench: median of odd and even counts, empty is zero") {
    CHECK(near(median(std::array{3.0, 1.0, 2.0}), 2.0));
    CHECK(near(median(std::array{4.0, 1.0, 3.0, 2.0}), 2.5));
    CHECK(near(median(std::array{7.0}), 7.0));
    CHECK(near(median(std::span<const double>{}), 0.0));
}

VIPER_TEST("bench: percentile is nearest-rank, always one of the samples") {
    std::array<double, 100> v{};
    for (std::size_t i = 0; i < v.size(); ++i) {
        v[v.size() - 1 - i] = static_cast<double>(i + 1);  // unsorted: 100 .. 1
    }
    CHECK(near(percentile(v, 95.0), 95.0));
    CHECK(near(percentile(v, 50.0), 50.0));
    CHECK(near(percentile(v, 100.0), 100.0));
    CHECK(near(percentile(v, 1.0), 1.0));
    CHECK(near(percentile(v, 0.0), 1.0));  // clamped to the smallest
    CHECK(near(percentile(std::array{1.0, 2.0, 3.0}, 95.0), 3.0));
    CHECK(near(percentile(std::array{1.0, 2.0, 3.0, 4.0}, 50.0), 2.0));
    CHECK(near(percentile(std::span<const double>{}, 95.0), 0.0));
    // One slow frame among 20 is the 100th percentile, not the 95th.
    std::array<double, 20> spike{};
    spike.fill(1.0);
    spike[7] = 50.0;
    CHECK(near(percentile(spike, 95.0), 1.0));
    CHECK(near(percentile(spike, 100.0), 50.0));
}

VIPER_TEST("bench: camera list parses, keeps the --air form and the confirmed flag") {
    const auto set = parse_cameras(
        "# comment\n\nconfirmed: no\n"
        "final-03l 36.2236,-115.049,6500,30,160\n"
        "  high_a   36.236,-115.035,9000,30.5,300  \r\n");
    CHECK(set.has_value());
    if (!set) {
        return;
    }
    CHECK(!set->confirmed);
    CHECK(set->cameras.size() == 2);
    CHECK(set->cameras[0].name == "final-03l");
    CHECK(near(set->cameras[0].lon_deg, -115.049));
    CHECK(set->cameras[0].air_text() == "36.2236,-115.049,6500,30,160");
    CHECK(near(set->cameras[1].heading_deg, 30.5));
    const auto yes = parse_cameras("confirmed: yes\na 1,2,3,4,5\n");
    CHECK(yes.has_value() && yes->confirmed);
}

VIPER_TEST("bench: camera list rejects malformed input") {
    CHECK(!parse_cameras("a 1,2,3,4,5\n"));  // no confirmed line
    CHECK(!parse_cameras("confirmed: maybe\n"));
    CHECK(!parse_cameras("confirmed: no\nconfirmed: no\n"));
    CHECK(!parse_cameras("confirmed: no\na 1,2,3,4\n"));      // four values
    CHECK(!parse_cameras("confirmed: no\na 1,2,3,4,5,6\n"));  // six values
    CHECK(!parse_cameras("confirmed: no\na 1,2,x,4,5\n"));
    CHECK(!parse_cameras("confirmed: no\na 91,2,3,4,5\n"));              // latitude
    CHECK(!parse_cameras("confirmed: no\na 1,2,3,360,5\n"));             // heading
    CHECK(!parse_cameras("confirmed: no\na 1,2,3,4,5\na 1,2,3,4,5\n"));  // duplicate
    CHECK(!parse_cameras("confirmed: no\nbad/name 1,2,3,4,5\n"));
    const auto none = parse_cameras("confirmed: no\n");
    CHECK(none.has_value() && none->cameras.empty());
}

VIPER_TEST("bench: the committed Nellis cameras parse") {
    std::ifstream file(std::string{VIPER_SOURCE_DIR} + "/tests/bench/nellis.cameras");
    CHECK(file.good());
    std::ostringstream text;
    text << file.rdbuf();
    const auto set = parse_cameras(text.str());
    CHECK(set.has_value());
    if (set) {
        CHECK(set->cameras.size() >= 3);
        for (const Camera& c : set->cameras) {  // inside the nellis-test box
            CHECK(c.lat_deg > 36.222 && c.lat_deg < 36.250);
            CHECK(c.lon_deg > -115.050 && c.lon_deg < -115.020);
        }
    }
}

VIPER_TEST("bench: run steps settle, warm up and sample by frame count") {
    RunSteps run(
        RunPlan{.idle_frames = 3, .settle_limit = 100, .warmup_frames = 2, .sample_frames = 4});
    // Loading, then idle for three frames in a row (an interruption restarts the count).
    CHECK(run.finish_frame(false) == Phase::Settling);
    CHECK(run.finish_frame(true) == Phase::Settling);
    CHECK(run.finish_frame(true) == Phase::Settling);
    CHECK(run.finish_frame(false) == Phase::Settling);
    CHECK(run.finish_frame(true) == Phase::Settling);
    CHECK(run.finish_frame(true) == Phase::Settling);
    CHECK(run.phase() == Phase::Settling);
    CHECK(run.finish_frame(true) == Phase::Settling);
    CHECK(run.phase() == Phase::Warmup);
    CHECK(run.settle_frames() == 7);
    CHECK(run.finish_frame(false) == Phase::Warmup);  // warm-up ignores the terrain
    CHECK(run.finish_frame(true) == Phase::Warmup);
    CHECK(run.phase() == Phase::Sampling);
    int sampled = 0;
    while (!run.finished()) {
        sampled += run.finish_frame(true) == Phase::Sampling ? 1 : 0;
    }
    CHECK(sampled == 4);
    CHECK(run.phase() == Phase::Done);
    CHECK(run.finish_frame(true) == Phase::Done);  // stays done
}

VIPER_TEST("bench: a terrain that never settles fails the run at the limit") {
    RunSteps run(
        RunPlan{.idle_frames = 3, .settle_limit = 10, .warmup_frames = 2, .sample_frames = 4});
    for (int i = 0; i < 9; ++i) {
        (void)run.finish_frame(false);
    }
    CHECK(!run.finished());
    (void)run.finish_frame(false);
    CHECK(run.phase() == Phase::Failed);
    CHECK(run.finished());
}

VIPER_TEST("bench: samples keep pass order, per-pass series and per-frame totals") {
    FrameSamples s;
    const std::array<PassSample, 2> f1{PassSample{"terrain", 1.0, 3, 1000, 0},
                                       PassSample{"tonemap", 0.5, 1, 2, 0}};
    const std::array<PassSample, 2> f2{PassSample{"terrain", 2.0, 4, 2000, 0},
                                       PassSample{"tonemap", 0.25, 1, 2, 0}};
    s.add_frame(f1, 1.75);
    s.add_frame(f2, 2.5);
    CHECK(s.frames() == 2);
    CHECK(s.passes().size() == 2);
    CHECK(s.passes()[0].name == "terrain");
    CHECK(s.passes()[0].gpu_ms.size() == 2);
    CHECK(s.passes()[0].draws == 4);  // the last frame's count
    CHECK(near(s.total_ms()[0], 1.5));
    CHECK(near(s.total_ms()[1], 2.25));
    CHECK(near(s.span_ms()[0], 1.75));
    CHECK(near(s.unattributed_ms()[0], 0.25));  // the span minus the passes' sum
    CHECK(near(s.unattributed_ms()[1], 0.25));
}

VIPER_TEST("bench: a pass that skips frames counts zero there") {
    FrameSamples s;
    const std::array<PassSample, 1> a{PassSample{"base", 1.0, 1, 1, 0}};
    const std::array<PassSample, 2> b{PassSample{"base", 1.0, 1, 1, 0},
                                      PassSample{"upload", 4.0, 1, 1, 0}};
    s.add_frame(a, 1.0);
    s.add_frame(b, 5.0);
    s.add_frame(a, 1.0);
    CHECK(s.passes()[1].gpu_ms.size() == 3);
    CHECK(near(s.passes()[1].gpu_ms[0], 0.0));
    CHECK(near(s.passes()[1].gpu_ms[1], 4.0));
    CHECK(near(s.passes()[1].gpu_ms[2], 0.0));
    CHECK(near(median(s.passes()[1].gpu_ms), 0.0));
}

VIPER_TEST("bench: late frames are display-time gaps over one and a half periods") {
    const std::int64_t period = 13'333'333;  // 75 Hz
    LateFrames lf;
    std::int64_t t = 1'000'000'000;
    lf.on_frame(t, period);
    t += period;
    lf.on_frame(t, period);  // on time
    t += period + period / 4;
    lf.on_frame(t, period);  // 1.25 periods: jitter, not late
    t += 2 * period;
    lf.on_frame(t, period);  // one period missed
    t += 4 * period;
    lf.on_frame(t, period);  // three missed
    CHECK(lf.frames() == 5);
    CHECK(lf.late() == 2);
    CHECK(lf.missed_periods() == 4);
    LateFrames steady;
    CHECK(steady.mean_interval_ms() == 0.0);
    for (std::int64_t f = 0; f < 5; ++f) {
        // Half rate from the first frame on: only the interval shows it.
        steady.on_frame(1'000'000'000 + f * 26'000'000, 22'000'000);
    }
    CHECK(steady.late() == 0 && near(steady.mean_interval_ms(), 26.0));
}

VIPER_TEST("bench: the headset's rate is measured, whatever the runtime claims") {
    constexpr std::int64_t kReal = 13'333'333;
    constexpr std::int64_t kClaimed = 11'111'111;  // SteamVR's, for a headset at 75 Hz
    LateFrames lf;
    std::int64_t t = 1'000'000'000;
    CHECK(!lf.on_frame(t, kClaimed) && lf.period_ns() == kClaimed);
    for (int f = 0; f < 200; ++f) {
        t += kReal + (f % 2 == 0 ? 150'000 : -150'000);
        CHECK(!lf.on_frame(t, kClaimed));
    }
    const auto measured = [&] { return static_cast<double>(lf.period_ns()) * 1e-6; };
    CHECK(std::abs(measured() - 13.33) < 0.2);
    CHECK(lf.rate_text().ends_with("(the runtime says 90.0)"));
    // Now one frame for two of the headset's pictures.
    for (int f = 0; f < 50; ++f) {
        t += 2 * kReal;
        CHECK(lf.on_frame(t, 2 * kClaimed));
    }
    CHECK(lf.late() == 50 && lf.missed_periods() == 50 && lf.periods_given() == 2);
    CHECK(std::abs(measured() - 13.33) < 0.2);
    CHECK(near(lf.missed_share(), 50.0 / 301.0));
    CHECK(lf.missed_lately() > lf.missed_share());  // the last 10 s are less than all
    for (int f = 0; f < 1000; ++f) {
        t += kReal;
        lf.on_frame(t, kClaimed);
    }
    CHECK(lf.late() == 50 && lf.missed_lately() == 0.0);
}

VIPER_TEST("bench: json strings are escaped") {
    CHECK(json_string("a\"b\\c\nd") == "\"a\\\"b\\\\c\\nd\"");
    CHECK(json_string(std::string_view{"x\x01", 2}) == "\"x\\u0001\"");
}

VIPER_TEST("bench: sampling frames with the terrain still loading are counted") {
    RunSteps run{
        RunPlan{.idle_frames = 1, .settle_limit = 10, .warmup_frames = 1, .sample_frames = 3}};
    CHECK(run.finish_frame(true) == Phase::Settling);
    CHECK(run.finish_frame(true) == Phase::Warmup);
    CHECK(run.finish_frame(true) == Phase::Sampling);   // sampled frame 1, idle
    CHECK(run.finish_frame(false) == Phase::Sampling);  // sampled frame 2, loading
    CHECK(run.busy_frames() == 1);
    CHECK(run.finish_frame(true) == Phase::Sampling);  // sampled frame 3, idle
    CHECK(run.phase() == Phase::Done);
    CHECK(run.busy_frames() == 1);
    CHECK(run.finish_frame(false) == Phase::Done);  // past the run: nothing counts
    CHECK(run.busy_frames() == 1);
}

VIPER_TEST("bench: the NVIDIA driver version is unpacked, others stay raw") {
    // 570.172.8 style: major<<22 | minor<<14 | patch<<6
    const std::uint32_t raw = (570U << 22) | (172U << 14) | (8U << 6);
    CHECK(driver_version_text(0x10DE, raw) == "570.172.8.0");
    CHECK(driver_version_text(0x1002, 0x1234) == "0x1234");
}

VIPER_TEST("bench: result row states commit, GPU, driver, resolution and the percentile pair") {
    FrameSamples s;
    for (int i = 1; i <= 20; ++i) {
        const std::array<PassSample, 1> pass{
            PassSample{"terrain", static_cast<double>(i), 2, 500, 0}};
        s.add_frame(pass, static_cast<double>(i) + 0.5);
    }
    RunInfo info;
    info.commit = "abc1234";
    info.gpu = "NVIDIA \"Test\" GPU";
    info.driver = "570.172.8.0";
    info.theatre = "nellis-test sha256:00ff";
    info.camera = Camera{"final-03l", 36.2236, -115.049, 6500, 30, 160};
    info.width = 2560;
    info.height = 1440;
    info.msaa = 4;
    info.render_scale = 1.0;
    info.exposure_ev100 = 14.0;
    info.utc_days = 9784.270833;
    info.warmup_frames = 120;
    info.settle_frames = 45;
    info.terrain = {.drawn = 12,
                    .resident = 40,
                    .pending = 0,
                    .lod_pixels = 6.0,
                    .range_cells = 0.0,
                    .mesh = "fixed",
                    .mesh_pixels = 2.0,
                    .triangles = 104448};
    const std::string row = format_row(info, s);
    CHECK(row.front() == '{' && row.back() == '}');
    CHECK(row.find('\n') == std::string::npos);
    CHECK(contains(row, "\"commit\":\"abc1234\""));
    CHECK(contains(row, "\"gpu\":\"NVIDIA \\\"Test\\\" GPU\""));
    CHECK(contains(row, "\"driver\":\"570.172.8.0\""));
    CHECK(contains(row, "\"mode\":\"flat\""));
    CHECK(contains(row,
                   "\"camera\":{\"name\":\"final-03l\",\"air\":\"36.2236,-115.049,6500,30,160\","
                   "\"confirmed\":false}"));
    CHECK(contains(row,
                   "\"resolution\":{\"width\":2560,\"height\":1440,\"views\":1,\"msaa\":4,\"render_"
                   "scale\":1.0000}"));
    CHECK(contains(row,
                   "\"fixed\":{\"exposure_ev100\":14.0000,\"utc_days_j2000\":9784.270833,\"sim\":"
                   "\"paused\",\"vsync\":false}"));
    CHECK(contains(row,
                   "\"run\":{\"settle_frames\":45,\"warmup_frames\":120,\"frames\":20,"
                   "\"busy_frames\":0,\"untimed_frames\":0}"));
    CHECK(contains(row,
                   "\"total\":{\"median_ms\":10.5000,\"p95_ms\":19.0000,\"p99_ms\":20.0000,"
                   "\"max_ms\":20.0000}"));
    CHECK(contains(row,
                   "\"span_ms\":{\"median_ms\":11.0000,\"p95_ms\":19.5000,\"p99_ms\":20.5000,"
                   "\"max_ms\":20.5000}"));
    CHECK(contains(row,
                   "\"unattributed_ms\":{\"median_ms\":0.5000,\"p95_ms\":0.5000,"
                   "\"p99_ms\":0.5000,\"max_ms\":0.5000,\"min_ms\":0.5000}"));
    CHECK(contains(row,
                   "{\"name\":\"terrain\",\"median_ms\":10.5000,\"p95_ms\":19.0000,\"p99_ms\":20."
                   "0000,\"max_ms\":20.0000,\"draws\":2,"
                   "\"triangles\":500,\"dispatch_groups\":0}"));
    CHECK(contains(row,
                   "\"terrain\":{\"drawn\":12,\"resident\":40,\"pending\":0,"
                   "\"lod_pixels\":6.0000,\"range_cells\":0.0000,\"mesh\":\"fixed\","
                   "\"mesh_pixels\":2.0000,\"triangles\":104448}"));
    CHECK(!contains(row, "\"vr\""));
    CHECK(!contains(row, "\"stress\""));  // only a --stress run states one
    // The row states the run as it ended, not as it asked to be.
    info.sim_paused = false;
    info.vsync = true;
    info.busy_frames = 3;
    info.untimed_frames = 2;
    const std::string actual = format_row(info, s);
    CHECK(contains(actual, "\"sim\":\"running\""));
    CHECK(contains(actual, "\"vsync\":true"));
    CHECK(contains(actual, "\"busy_frames\":3,\"untimed_frames\":2}"));

    CHECK(!contains(actual, "\"memory\""));
    info.memory = MemoryInfo{4011, -12};
    CHECK(contains(format_row(info, s), "\"memory\":{\"used_mb\":4011,\"least_left_mb\":-12}"));

    info.vr = VrInfo{75.0, true, 13.3333, 600, 2, 3, 13.4};
    info.validation = true;
    const std::string vr = format_row(info, s);
    CHECK(contains(vr, "\"mode\":\"vr\""));
    CHECK(contains(vr, "\"validation\":true"));
    CHECK(contains(vr,
                   "\"vr\":{\"target_hz\":75.0000,\"eye_mask\":true,\"runtime_period_ms\":13.3333,"
                   "\"frames\":600,"
                   "\"late_frames\":2,\"missed_periods\":3,\"frame_interval_ms\":13.4000}"));
}

VIPER_TEST("bench: a list of views has a name and options on every line") {
    const auto views = parse_views(
        "# all skies\n\n decks-low  --view 36.1,-115.2,3600,250,10 --fov 60 # from below\r\n"
        "\t#decks-old --fov 5\nplain\n");
    CHECK(views.has_value() && views->size() == 2);
    if (views && views->size() == 2) {
        CHECK((*views)[0].name == "decks-low" && (*views)[1].name == "plain");
        CHECK(((*views)[0].options ==
               std::vector<std::string>{"--view", "36.1,-115.2,3600,250,10", "--fov", "60"}));
        CHECK((*views)[1].options.empty());
    }
    const auto none = parse_views("");
    CHECK(none && none->empty());
    // The name becomes that of a file in the output directory.
    for (const char* wrong : {"a --fov 60\na", "--fov 60", "../up", "a/b", "C:x", "."}) {
        CHECK(!parse_views(wrong).has_value());
    }
}

VIPER_TEST("bench: a clouds run's row states the settings its cost depends on") {
    FrameSamples s;
    const std::array<PassSample, 2> passes{PassSample{"clouds march", 0.4, 0, 1, 0},
                                           PassSample{"clouds upsample", 0.1, 0, 1, 0}};
    s.add_frame(passes, 0.5);
    RunInfo info;
    CHECK(!contains(format_row(info, s), "\"clouds\":"));
    info.clouds = CloudsInfo{"target", 0.5, 64, "decks,seed=3"};
    const std::string row = format_row(info, s);
    CHECK(contains(row,
                   "\"clouds\":{\"quality\":\"target\",\"march_scale\":0.5000,\"max_samples\":64,"
                   "\"sky\":\"decks,seed=3\",\"march_width\":0,\"march_height\":0}"));
    // The pass names are the ones the graph reports: the clouds passes are in the row.
    CHECK(contains(row, "\"name\":\"clouds march\""));
    CHECK(contains(row, "\"name\":\"clouds upsample\""));
    CHECK(row.back() == '}' && row.find('\n') == std::string::npos);
}

VIPER_TEST(
    "bench: a stress run's row states the scene, its density, the knob and what the cull kept") {
    FrameSamples s;
    const std::array<PassSample, 1> pass{PassSample{"stress cull", 0.5, 0, 0, 16}};
    s.add_frame(pass, 0.5);
    RunInfo info;
    CHECK(!contains(format_row(info, s), "\"stress\""));
    StressInfo st;
    st.scene = "vegas";
    st.scene_hash = "00ff00ff00ff00ff";
    st.buildings = 98765;
    st.ribbon_chunks = 4321;
    st.trees = 1000000;
    st.tree_distance_m = 5000.0;
    st.min_pixels = 2.5;
    st.tree_far_pixels = 8.0;
    st.instanced_far = 200000;
    st.blocks_visible = 1500;
    st.instanced_visible = 250000;
    st.indirect_count = true;
    info.stress = st;
    const std::string row = format_row(info, s);
    CHECK(contains(row,
                   "\"stress\":{\"scene\":\"vegas\",\"scene_hash\":\"00ff00ff00ff00ff\","
                   "\"buildings\":98765,\"ribbon_chunks\":4321,\"trees\":1000000,"
                   "\"tree_distance_m\":5000.0000,\"min_pixels\":2.5000,"
                   "\"tree_far_pixels\":8.0000,\"blocks_visible\":1500,"
                   "\"instanced_visible\":250000,\"instanced_far\":200000,"
                   "\"indirect_count\":true}"));
    CHECK(!contains(row, "\"shadows\""));
    info.stress->shadows = ShadowInfo{.trees = true,
                                      .freeze = false,
                                      .size = 2048,
                                      .levels = 2,
                                      .strength = 0.75,
                                      .view_cull = true,
                                      .far_texels = 2.0,
                                      .sun_elevation_deg = 10.0,
                                      .format = "D16",
                                      .block_casters = {12, 34},
                                      .tree_casters = {5, 0}};
    CHECK(contains(
        format_row(info, s),
        "\"indirect_count\":true,\"shadows\":{\"trees\":true,\"freeze\":false,"
        "\"size\":2048,\"levels\":2,\"strength\":0.7500,\"far_texels\":2.0000,\"view_cull\":true,"
        "\"sun_elevation_deg\":10.0000,"
        "\"format\":\"D16\",\"block_casters\":[12,34],\"tree_casters\":[5,0]}}"));
    CHECK(row.back() == '}' && row.find('\n') == std::string::npos);
}

VIPER_TEST("bench: a late headset frame is reported with the stages and GPU times before it") {
    LateFrameLog log{2};
    constexpr std::int64_t kPeriod = 13'000'000;
    std::uint64_t now = 1'000'000'000;
    std::int64_t display = 1'030'000'000;
    std::vector<std::string> reports;
    for (int f = 0; f < 12; ++f) {
        log.mark(VrStage::Other, now);
        now += 5'000'000;
        log.mark(VrStage::Wait, now);
        now += f == 5 ? 14'000'000 : 1'000'000;  // frame 5 is held up while building
        log.mark(VrStage::Build, now);
        now += 7'000'000;
        display += f == 6 ? 2 * kPeriod : kPeriod;  // so the runtime skips one at frame 6
        // The GPU time arriving in frame f is of frame f - 2.
        for (std::string& r : log.finish(display, kPeriod, static_cast<double>(f - 2))) {
            CHECK(f == 8);
            reports.push_back(std::move(r));
        }
    }
    CHECK(reports.size() == 1);
    CHECK(log.late().late() == 1 && log.late().missed_periods() == 1);
    CHECK(contains(reports[0], "late frame 6 (1 so far)"));
    CHECK(contains(reports[0],
                   "wait 5.0 fence 0.0 build 14.0 images 0.0 submit 0.0 hand-over 0.0 | gpu 5.0"));
    CHECK(contains(reports[0], "| gpu 4.0 |") && contains(reports[0], "| gpu 6.0 |"));
}

VIPER_TEST("bench: a lasting change of the runtime's lead is reported once, a short one never") {
    LateFrameLog log{2};
    constexpr std::int64_t kPeriod = 13'000'000;
    std::vector<std::pair<int, std::string>> reports;
    CHECK(log.recent().empty());
    for (int f = 0; f < 200; ++f) {
        const std::int64_t waited = 1'000'000'000 + f * kPeriod;
        log.mark(VrStage::Wait, static_cast<std::uint64_t>(waited));
        const bool longer = f >= 100 || (f >= 50 && f < 60);
        const std::int64_t jitter = std::int64_t{f % 3} * 200'000;
        const std::int64_t display = waited + (longer ? 22'900'000 : 16'900'000) + jitter;
        for (std::string& r : log.finish(display, kPeriod, 5.0)) {
            reports.emplace_back(f, std::move(r));
        }
    }
    CHECK(reports.size() == 2);
    CHECK(reports[0].first == 29 && contains(reports[0].second, "start 16.9 ms before"));
    CHECK(reports[1].first == 129 && contains(reports[1].second, "now start 23.1 ms before"));
    CHECK(contains(log.recent(), "| gpu 5.0 | ahead 2"));
}

VIPER_TEST("bench: a runtime that halves the frame rate is reported, once for all its frames") {
    LateFrameLog log{2};
    std::vector<std::string> reports;
    std::int64_t now = 1'000'000'000;
    for (int f = 0; f < 28; ++f) {
        const std::int64_t period = f < 10 || f >= 20 ? 11'111'111 : 22'222'222;
        now += period;
        log.mark(VrStage::Wait, static_cast<std::uint64_t>(now));
        for (std::string& r : log.finish(now + 17'000'000, period + f % 2, 9.0)) {
            reports.push_back(std::move(r));
        }
    }
    CHECK(reports.size() == 3);
    CHECK(contains(reports[0], "a frame only every 22.2 ms from here (2 periods); gpu 9.0 ms"));
    CHECK(contains(reports[1], "late frame 10 "));
    CHECK(contains(reports[2], "a frame every 11.1 ms again"));
    CHECK(log.late().late() == 10 && log.late().missed_periods() == 10);
}

VIPER_TEST("bench: a sweep runs linearly from the first sampled frame to the last") {
    const Camera from{"a", 36.0, -115.0, 3000, 90, 200};
    const Camera to{"b", 37.0, -116.0, 5000, 180, 400};
    CHECK(sweep_camera(from, to, 0, 5) == from);
    const Camera last = sweep_camera(from, to, 4, 5);
    CHECK(last.name == "a");
    CHECK(last.air_text() == to.air_text());
    CHECK(sweep_camera(from, to, 2, 5).air_text() == "36.5,-115.5,4000,135,300");
    CHECK(sweep_camera(from, to, 9, 5) == last);  // past the end: stays
    CHECK(sweep_camera(from, to, 0, 1) == from);  // one frame: no division by zero
}

VIPER_TEST("bench: a sweep turns the shorter way through north") {
    const Camera from{"a", 0, 0, 0, 350, 0};
    const Camera to{"b", 0, 0, 0, 30, 0};
    CHECK(near(sweep_camera(from, to, 1, 5).heading_deg, 0.0));
    CHECK(near(sweep_camera(from, to, 2, 5).heading_deg, 10.0));
    CHECK(near(sweep_camera(to, from, 3, 5).heading_deg, 0.0));
}

VIPER_TEST("bench: the sample index counts sampled frames") {
    RunSteps run{
        RunPlan{.idle_frames = 1, .settle_limit = 10, .warmup_frames = 2, .sample_frames = 3}};
    (void)run.finish_frame(true);
    (void)run.finish_frame(true);
    CHECK(run.sample_index() == 0);  // warming up
    (void)run.finish_frame(true);
    CHECK(run.sample_index() == 0);  // the first sample is next
    (void)run.finish_frame(true);
    CHECK(run.sample_index() == 1);
}

VIPER_TEST("bench: a sweep run's row states both ends and the sampled frames") {
    FrameSamples s;
    s.add_frame({}, 1.0);
    s.add_frame({}, 1.0);
    RunInfo info;
    info.camera = Camera{"a", 36, -115, 3000, 90, 200};
    CHECK(!contains(format_row(info, s), "\"sweep\""));
    info.sweep_to = Camera{"b", 37, -116, 5000, 180, 400};
    CHECK(contains(format_row(info, s),
                   "\"sweep\":{\"from\":{\"name\":\"a\",\"air\":\"36,-115,3000,90,200\"},"
                   "\"to\":{\"name\":\"b\",\"air\":\"37,-116,5000,180,400\"},\"frames\":2}"));
}

VIPER_TEST("bench: the flight recorder writes what was before and after, each frame once") {
    FlightRecorder recorder{2};
    std::vector<std::string> lines;
    const auto fly = [&](std::uint64_t from, std::uint64_t to) {
        for (std::uint64_t f = from; f < to; ++f) {
            FrameRecord r;
            r.span_ms = static_cast<double>(f) - 2.0;  // of the frame two before
            recorder.add({f, static_cast<double>(f) / 75.0, f == 1000 ? 1U : 0U, "--view"}, r);
            if (f == 1000 || f == 1020 || f == 1500) {
                recorder.keep();
            }
            std::vector<std::string> due = recorder.due();
            CHECK(due.size() <= 8);
            std::ranges::move(due, std::back_inserter(lines));
        }
    };
    fly(0, 1000);
    CHECK(lines.empty());
    fly(1000, 1400);
    // From 3 s before the first moment to 1 s after the second.
    CHECK(lines.size() == 320);
    for (std::size_t i = 0; i < lines.size(); ++i) {
        const std::uint64_t f = 776 + i;
        CHECK(lines[i].starts_with(std::format("{{\"frame\":{},\"span_ms\":{}.0000,", f, f)));
        CHECK(contains(lines[i], f == 1000 ? "\"missed\":1" : "\"missed\":0"));
    }
    CHECK(lines.front().ends_with(",\"at_s\":10.3467,\"missed\":0,\"seen\":\"--view\"}"));
    fly(1400, 2000);
    CHECK(lines.size() == 620);
    CHECK(lines[320].starts_with("{\"frame\":1276,"));
}

VIPER_TEST("bench: a frame's series line") {
    FrameRecord r;
    r.passes = {{"terrain upload", 0.25, 0, 0, 0}, {"scene", 4.0, 1, 2, 0}};
    r.span_ms = 4.5;
    r.uploaded_this_frame = 24;
    r.shadow_updates = 8;
    const std::string line =
        "{\"frame\":7,\"span_ms\":4.5000,\"passes\":[{\"name\":\"terrain upload\",\"ms\":0.2500},"
        "{\"name\":\"scene\",\"ms\":4.0000}],\"uploaded_this_frame\":24,\"shadow_updates\":8";
    CHECK(format_frame(7, r) == line + "}");
    r.blocks_visible = 1500;
    CHECK(format_frame(7, r) == line + ",\"blocks_visible\":1500}");
}
