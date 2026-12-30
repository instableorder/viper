// Benchmark harness logic (visual fidelity slice, PR 0). Pure functions and
// small value types: no Vulkan, no clock. A run is driven by frame count, so
// it is reproducible: settle, warm up, then sample N frames.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::bench {

// ---- statistics ---------------------------------------------------------------

// Median; the mean of the two middle values for an even count. 0 if empty.
[[nodiscard]] double median(std::span<const double> values);

// Nearest-rank percentile, p in (0, 100]: the ceil(p/100 * N)-th smallest
// value, so it is always one of the samples. 0 if empty.
[[nodiscard]] double percentile(std::span<const double> values, double p);

// The high percentiles the results report; a stutter is a one-in-a-hundred frame, so p99
// and the maximum sit next to p95.
inline constexpr double kHighPercentile = 95.0;
inline constexpr double kTailPercentile = 99.0;

// Largest value; 0 if empty.
[[nodiscard]] double maximum(std::span<const double> values);

// ---- cameras ------------------------------------------------------------------

// One committed camera, in the form of the app's --air flag.
struct Camera {
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double altitude_ft = 0.0;
    double heading_deg = 0.0;
    double speed_kt = 0.0;

    [[nodiscard]] std::string air_text() const;  // "lat,lon,ft,hdg,kt"
    bool operator==(const Camera&) const = default;
};

struct CameraSet {
    // False until the owner has confirmed the coordinates; carried into
    // every result row.
    bool confirmed = false;
    std::vector<Camera> cameras;
};

// Text format: '#' comments and blank lines are skipped; one line
// "confirmed: yes|no"; every other line "NAME LAT,LON,FT,HDG,KT". Nullopt on
// any malformed or duplicate line, or a missing "confirmed" line.
[[nodiscard]] std::optional<CameraSet> parse_cameras(std::string_view text);

// The camera of sampled frame `frame` (from 0) of a sweep of `frames` frames:
// linear from `from` at the first to `to` at the last, the heading the shorter
// way round. Keeps the name of `from`.
[[nodiscard]] Camera sweep_camera(const Camera& from, const Camera& to, std::uint32_t frame,
                                  std::uint32_t frames);

// ---- views --------------------------------------------------------------------

// The words of a line, up to a '#'.
[[nodiscard]] std::vector<std::string> split_words(std::string_view line);

// A view of viper --views: a name, and the options that show it.
struct View {
    std::string name;
    std::vector<std::string> options;
};
// Text format: '#' comments and blank lines are skipped, every other line is a name and options.
// Nullopt if there is a name twice, or one that cannot be a file's.
[[nodiscard]] std::optional<std::vector<View>> parse_views(std::string_view text);

// ---- run steps ----------------------------------------------------------------

struct RunPlan {
    std::uint32_t idle_frames = 30;     // consecutive frames with nothing pending
    std::uint32_t settle_limit = 7200;  // frames to wait for the terrain at most
    std::uint32_t warmup_frames = 120;  // after settling, not measured
    std::uint32_t sample_frames = 600;  // measured
};

enum class Phase : std::uint8_t { Settling, Warmup, Sampling, Done, Failed };

// Steps a run by frame index, never by wall clock.
class RunSteps {
public:
    explicit RunSteps(const RunPlan& plan) : plan_(plan) {}

    // A rendered frame is complete. Returns the phase that frame belonged to
    // (record its samples only if Sampling) and moves on.
    Phase finish_frame(bool terrain_idle);

    [[nodiscard]] Phase phase() const noexcept { return phase_; }
    [[nodiscard]] bool finished() const noexcept {
        return phase_ == Phase::Done || phase_ == Phase::Failed;
    }
    // The index of the next sampled frame; 0 until sampling starts.
    [[nodiscard]] std::uint32_t sample_index() const noexcept {
        return phase_ == Phase::Sampling ? phase_frames_ : 0;
    }
    [[nodiscard]] std::uint32_t settle_frames() const noexcept { return settle_frames_; }
    // Sampling frames in which the terrain was still loading or refreshing
    // shadow caches: their costs are in the samples, so a row carrying a
    // non-zero value is skewed.
    [[nodiscard]] std::uint32_t busy_frames() const noexcept { return busy_frames_; }

private:
    RunPlan plan_;
    Phase phase_ = Phase::Settling;
    std::uint32_t settle_frames_ = 0;
    std::uint32_t idle_run_ = 0;
    std::uint32_t phase_frames_ = 0;
    std::uint32_t busy_frames_ = 0;
};

// ---- samples ------------------------------------------------------------------

// One pass of one frame, raw (not smoothed).
struct PassSample {
    std::string name;
    double gpu_ms = 0.0;
    std::uint32_t draws = 0;
    std::uint64_t triangles = 0;
    std::uint64_t dispatch_groups = 0;
};

struct PassSeries {
    std::string name;
    std::vector<double> gpu_ms;
    std::uint32_t draws = 0;  // of the last frame
    std::uint64_t triangles = 0;
    std::uint64_t dispatch_groups = 0;
};

class FrameSamples {
public:
    // One frame's passes and the frame's timestamp span. The per-frame total is
    // the sum of that frame's passes; the unattributed time is the span minus
    // that total. A pass missing from a frame (terrain uploads, shadow updates)
    // counts 0 ms there, so every series has one value per frame.
    void add_frame(std::span<const PassSample> passes, double span_ms);

    [[nodiscard]] std::size_t frames() const noexcept { return total_ms_.size(); }
    [[nodiscard]] const std::vector<PassSeries>& passes() const noexcept { return passes_; }
    [[nodiscard]] const std::vector<double>& total_ms() const noexcept { return total_ms_; }
    [[nodiscard]] const std::vector<double>& span_ms() const noexcept { return span_ms_; }
    [[nodiscard]] const std::vector<double>& unattributed_ms() const noexcept {
        return unattributed_ms_;
    }

private:
    std::vector<PassSeries> passes_;  // in order of first appearance
    std::vector<double> total_ms_;
    std::vector<double> span_ms_;
    std::vector<double> unattributed_ms_;
};

// One frame on its own, for the per-frame series and the spike log.
struct FrameRecord {
    std::vector<PassSample> passes;
    double span_ms = 0.0;
    std::uint32_t uploaded_this_frame = 0;        // terrain nodes
    std::uint32_t shadow_updates = 0;             // terrain shadow caches
    std::optional<std::uint32_t> blocks_visible;  // only with a stress scene
};

// One line of JSON (no trailing newline). `frame` is the caller's index.
[[nodiscard]] std::string format_frame(std::uint64_t frame, const FrameRecord& record);

// ---- OpenXR frame timing --------------------------------------------------------

// A frame is late when the display time moved by more than 1.5 of the headset's
// periods since the previous frame: the runtime reprojected or repeated an
// earlier picture. The periods missed are counted too. When the runtime halves
// the frame rate, every frame is late.
//
// The headset's period is measured. The one the runtime claims can be wrong:
// SteamVR on Linux claims 90 Hz for a headset that it runs at 75. How many
// periods it gives a frame is right: the claim doubles at half rate.
class LateFrames {
public:
    // Whether this frame is late. `claimed_ns`: the runtime's period.
    bool on_frame(std::int64_t display_time_ns, std::int64_t claimed_ns);

    // The headset's; the runtime's claim until enough frames were shown, 0 before the first.
    [[nodiscard]] std::int64_t period_ns() const noexcept { return period_ns_; }
    // How many of them the runtime gives a frame.
    [[nodiscard]] std::int64_t periods_given() const noexcept { return given_; }
    // Shares of the headset's pictures without a new frame, 0..1: since the start, and in the
    // last ten seconds.
    [[nodiscard]] double missed_share() const noexcept;
    [[nodiscard]] double missed_lately() const noexcept;
    // "75.0 Hz", and what the runtime claims if that is something else.
    [[nodiscard]] std::string rate_text() const;

    [[nodiscard]] std::uint32_t frames() const noexcept { return frames_; }
    [[nodiscard]] std::uint32_t late() const noexcept { return late_; }
    [[nodiscard]] std::uint32_t missed_periods() const noexcept { return missed_; }
    // The mean step of the display time, 0 before the second frame.
    [[nodiscard]] double mean_interval_ms() const noexcept;

private:
    struct Shown {
        std::int64_t at_ns = 0;
        std::uint32_t missed = 0;  // periods before it
    };
    static constexpr std::size_t kEnough = 32;
    std::array<std::int64_t, 128> steps_{};  // the latest ones, each for one period
    std::size_t measured_ = 0;               // steps in all
    std::int64_t period_ns_ = 0;
    std::int64_t claimed_ns_ = 0;  // the shortest so far: that for one period
    std::int64_t given_ = 0;
    std::deque<Shown> lately_;
    std::int64_t first_ = 0;
    std::optional<std::int64_t> previous_;
    std::uint32_t frames_ = 0;
    std::uint32_t late_ = 0;
    std::uint32_t missed_ = 0;
};

// The stages of a headset frame on the main thread, in order.
enum class VrStage : std::uint8_t { Other, Wait, Fence, Build, Images, Submit, HandOver };
inline constexpr std::size_t kVrStages = 7;

// Where the time went around a late frame. Each stage runs from the mark before
// it to its own. A late frame is noticed when the runtime skips a period, but its
// cause is in the frames before, and a frame's GPU time is known `gpu_delay`
// frames later: the report covers the three frames up to the late one.
//
// It also reports when the runtime starts handing out frames earlier or later
// before their display, for good: SteamVR does so after some late frames; and when
// it gives a frame more periods or fewer: SteamVR halves the rate of an app that is
// too slow for a frame. Of the late frames in a row only the first is reported.
class LateFrameLog {
public:
    explicit LateFrameLog(std::uint32_t gpu_delay) : gpu_delay_(gpu_delay) {}

    void mark(VrStage stage, std::uint64_t now_ns);
    // The frame is handed over. `display_ns`: when it is shown, on the marks'
    // clock; `gpu_ms`: of the frame `gpu_delay` before. The reports that are due
    // (late frames one at a time: more while one is pending are only counted).
    [[nodiscard]] std::vector<std::string> finish(std::int64_t display_ns, std::int64_t period_ns,
                                                  double gpu_ms);

    // The latest three frames whose GPU time is known.
    [[nodiscard]] std::string recent() const;
    [[nodiscard]] const LateFrames& late() const noexcept { return late_; }

private:
    struct Entry {
        std::array<double, kVrStages> ms{};
        double ahead_ms = 0.0;  // from the end of the wait to the display time
        double gpu_ms = 0.0;
    };
    static constexpr std::size_t kKept = 8;
    static constexpr double kSameLeadMs = 2.0;
    static constexpr int kSteadyFrames = 30;
    [[nodiscard]] std::string stages(std::uint64_t last) const;  // three frames up to `last`
    [[nodiscard]] std::optional<std::string> follow_lead(double ahead_ms);
    std::uint32_t gpu_delay_;
    std::int64_t given_ = 0;  // LateFrames::periods_given
    bool was_late_ = false;
    std::array<Entry, kKept> entries_{};
    Entry current_{};
    std::uint64_t last_mark_ns_ = 0;
    std::uint64_t waited_ns_ = 0;
    std::uint64_t frame_ = 0;
    std::optional<std::uint64_t> reported_;  // the late frame a report is due for
    std::optional<double> lead_ms_;          // the runtime's settled lead
    double new_lead_ms_ = 0.0;               // a lead held for new_lead_frames_ frames
    int new_lead_frames_ = 0;
    LateFrames late_;
};

// ---- flight recorder ------------------------------------------------------------

// What is known about a frame as it is submitted.
struct FlownFrame {
    std::uint64_t frame = 0;
    double at_s = 0.0;         // on the log's clock
    std::uint32_t missed = 0;  // headset periods without a new picture before it
    std::string seen;          // the options that show the view again
};

// Holds the latest seconds of a flight, frame by frame. When something happens keep() has the
// frames before and after it written down, as lines like those of a series (format_frame).
class FlightRecorder {
public:
    static constexpr std::uint64_t kBefore = 225;  // 3 s at 75 Hz
    static constexpr std::uint64_t kAfter = 75;

    // A frame's GPU times are known `gpu_delay` frames later.
    explicit FlightRecorder(std::uint32_t gpu_delay) : gpu_delay_(gpu_delay) {}

    // One frame was submitted. `record`: of the frame `gpu_delay` before.
    void add(FlownFrame now, FrameRecord record);
    void keep();
    // The next lines to write, a few at a time: all at once would hold up the frame.
    [[nodiscard]] std::vector<std::string> due();

private:
    struct Entry {
        FlownFrame flown;
        FrameRecord record;
    };
    static constexpr std::uint64_t kAtOnce = 8;
    static constexpr std::size_t kKept = kBefore + kAfter;
    std::uint32_t gpu_delay_;
    std::array<Entry, kKept> entries_{};
    std::uint64_t added_ = 0;
    std::uint64_t next_ = 0;   // the next one to write,
    std::uint64_t until_ = 0;  // up to this one
};

// ---- result row -------------------------------------------------------------------

struct VrInfo {
    double target_hz = 0.0;  // the refresh rate this run was labelled with
    bool eye_mask = false;   // what the lenses hide was left out
    double runtime_period_ms = 0.0;
    std::uint32_t frames = 0;
    std::uint32_t late_frames = 0;
    std::uint32_t missed_periods = 0;
    double frame_interval_ms = 0.0;  // LateFrames::mean_interval_ms
};

struct TerrainCounts {
    std::uint32_t drawn = 0;
    std::uint32_t resident = 0;
    std::uint32_t pending = 0;
    double lod_pixels = 0.0;  // the density knob (viper --terrain-lod-pixels)
    double range_cells =
        0.0;           // effective mesh cells drawn (kMinCells clamp makes the knob saturate)
    std::string mesh;  // how the grids are chosen (viper --terrain-mesh)
    double mesh_pixels = 0.0;  // the error a coarser grid may have (--terrain-mesh-pixels)
    std::uint64_t triangles = 0;
};

// The stress scene's sun shadows (--stress-shadows): the switches the cost depends on, the
// sun they were drawn for and the casters drawn into each level of the maps.
struct ShadowInfo {
    bool trees = false;
    bool freeze = false;
    std::uint32_t size = 0;
    std::uint32_t levels = 0;
    double strength = 0.0;
    bool view_cull = false;   // low far casters only near the view
    double far_texels = 0.0;  // the shortest building shadow in the farthest level
    double sun_elevation_deg = 0.0;
    std::string format;                        // "D16" or "D32"
    std::vector<std::uint32_t> block_casters;  // per level: blocks of buildings
    std::vector<std::uint32_t> tree_casters;
};

// The stress scene of a run (viper --stress): what was loaded and what the cull
// kept, so a row states the density it was measured at and the distance knob.
struct StressInfo {
    std::string scene;            // the scene id
    std::string scene_hash;       // of the scene file, 16 hex digits
    std::uint32_t buildings = 0;  // instances loaded
    std::uint32_t ribbon_chunks = 0;
    std::uint32_t trees = 0;
    double tree_distance_m = 0.0;      // the knob: instanced meshes beyond it are culled (0: none)
    double min_pixels = 0.0;           // the knob: smaller instances are not drawn (0: all are)
    double tree_far_pixels = 0.0;      // the knob: smaller trees take the simple crown (0: none)
    std::uint32_t blocks_visible = 0;  // of buildings and ribbons, kept by the cull at the end
    std::uint32_t instanced_visible = 0;
    std::uint32_t instanced_far = 0;  // of those, with the simple crown
    bool indirect_count = false;
    std::optional<ShadowInfo> shadows;  // only with sun shadows on
};

// The clouds of a run (viper --clouds): the knobs the cost depends on, so a row says which
// setting it is.
struct CloudsInfo {
    std::string quality;  // clouds::quality_name
    double march_scale = 0.0;
    std::uint32_t max_samples = 0;  // the most a ray may take (clouds::effective_steps)
    std::string sky;                // clouds::weather_text
    std::uint32_t march_width = 0;  // march image as drawn (0: not yet known)
    std::uint32_t march_height = 0;
    std::string
        rays{};  // clouds::ray_text of each march, one after the other; empty if not counted
};

// What the GPU counted for a part of the scene in one frame, all views together.
struct CountInfo {
    std::string name;
    std::uint64_t triangles = 0;
    std::uint64_t in_view = 0;  // left after clipping
    std::uint64_t pixels = 0;   // shaded
};

// Everything a row states besides the samples.
// GPU memory while sampling. Other programs take from what is left; near 0 the
// driver moves images out of the GPU's memory and the times mean nothing.
struct MemoryInfo {
    std::int64_t used_mb = 0;        // by this process, at the end of the run
    std::int64_t least_left_mb = 0;  // over the sampled frames
};

struct RunInfo {
    std::string commit;
    std::string gpu;
    std::string driver;
    std::string theatre;  // identity of the theatre (checksum), not its path
    Camera camera;
    std::optional<Camera> sweep_to;  // --bench-sweep: the run flew from `camera` to here
    bool cameras_confirmed = false;
    std::uint32_t width = 0;  // swapchain, or one eye in VR
    std::uint32_t height = 0;
    std::uint32_t views = 1;
    std::uint32_t msaa = 4;
    double render_scale = 1.0;
    double exposure_ev100 = 0.0;
    double utc_days = 0.0;  // the fixed date and time: days since J2000.0
    bool validation = false;
    std::uint32_t warmup_frames = 0;
    std::uint32_t settle_frames = 0;
    std::uint32_t busy_frames = 0;     // sampling frames with the terrain loading or
                                       // refreshing shadow caches
    std::uint64_t untimed_frames = 0;  // frames whose GPU timestamps were not ready
    bool sim_paused = true;            // the clock state when the run ended
    bool vsync = false;                // the window presented with vsync (FIFO)
    std::uint32_t validation_warnings = 0;
    std::uint32_t validation_errors = 0;
    TerrainCounts terrain;
    std::optional<VrInfo> vr;
    std::optional<StressInfo> stress;  // only with --stress
    std::optional<CloudsInfo> clouds;  // only with clouds drawn when the run ended
    std::optional<MemoryInfo> memory;
    std::vector<CountInfo> counts;  // only with --count-triangles
};

// One line of JSON (no trailing newline); the results file is generated from
// these lines (tools/bench/update_results.py).
[[nodiscard]] std::string format_row(const RunInfo& info, const FrameSamples& samples);

// A JSON string literal, quotes included.
[[nodiscard]] std::string json_string(std::string_view text);

// "major.minor.patch.build" for NVIDIA's packed driver version, else the raw
// value in hex (Vulkan leaves the encoding to the vendor).
[[nodiscard]] std::string driver_version_text(std::uint32_t vendor_id, std::uint32_t raw);

}  // namespace viper::bench
