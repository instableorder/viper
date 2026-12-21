// The every-10-ticks trace engine (W08 P3a, docs/plans/W08-scenarios-and-
// telemetry.md "Telemetry" — the --trace bullet: "CSV of every munition every
// 10 ticks"): the CSV of the flyout predictor that W18 consumes as its
// tuning data. The scenario runner (tests/weapons/scenario_runner.cpp) drives
// it — one row per (tick, live munition) every kTraceEveryTicks ticks — and
// the acceptance test (tests/unit/test_trace.cpp) drives the same code: a 30 s
// trace of test_round_head_on written here and read back here, row for row.
// Header-only like sweep_engine.hpp, so the format has one implementation and
// the acceptance test needs no second compilation unit.
//
// The format: CSV, one header row, then one row per (tick, munition) pair —
// the tick a multiple of kTraceEveryTicks (the cadence note below). The row
// order is deterministic (DR-02): ticks ascending, munition ids ascending
// within a tick — the writer's caller supplies the order (the runner sorts
// each tick's rows by id) and the reader keeps file order. The columns, in
// order (trace::kHeader):
//
//   tick             the sim tick the row describes, always a multiple of
//                    kTraceEveryTicks. The runner's convention: the tick that
//                    just ran, and the row holds that tick's end-of-tick
//                    state — the same tick the runner reports as end_tick and
//                    logs its fire lines against. A munition's first row is
//                    its fire tick when the fire tick is a multiple of the
//                    cadence, otherwise the next multiple (a round fired
//                    off-cadence has no row at its fire tick); its death tick
//                    has no row (a dead munition is not live, and the end
//                    state is the verdict's business).
//   time_s           tick × sim::kTickSeconds, in seconds
//   munition         the munition's SimId
//   pos_x..pos_z     the ECEF position, metres
//   vel_x..vel_z     the ECEF velocity, m/s
//   command_g        the commanded lateral g (see the command-g note below),
//                    or nan: the munition has no MunitionGuidance
//   achieved_g       the achieved lateral g (see the achieved-g note below)
//   g_available      the available g (PointMass::g_available, already in g)
//   seeker_state     MunitionSeeker::state (seeker_state::*, 0..3) as a
//                    double, or nan: the munition has no seeker
//   seeker_signal    MunitionSeeker::signal, or nan: no seeker
//   seeker_threshold MunitionSeeker::threshold, or nan: no seeker
//
// The command-g column, the plan's "command" field, stated plainly because
// the component gives a vector, not a number. MunitionGuidance::accel_command
// is the *commanded* lateral acceleration (ECEF, m/s² — what step_body is
// asked for; guidance.hpp). The trace divides its magnitude by fm::kG0
// (9.80665, the standard gravity the sim itself uses — body.cpp computes
// g_available as a_lim_ramped / fm::kG0), so command_g is in the same unit,
// g, as achieved_g and g_available, and the three read together: command_g
// is what the guidance asked for, achieved_g what the airframe delivered,
// g_available what the airframe could give — the "wanted more g than
// available" comparison the plan's overload reason is about reads directly
// off command_g against g_available. When the munition has no
// MunitionGuidance at all (test_round: GuidanceKind::None — spawn creates no
// such component), command_g is nan, not zero: nan means "this munition has
// no guidance to command", honestly, like the nan seeker columns. A guided
// round (kestrel: pronav) carries the real commanded g.
//
// The achieved-g decision, in the same terms. PointMass::accel_achieved is
// the achieved *lateral* acceleration (ECEF, m/s², after lag and limits —
// gravity is not part of it; see body.hpp). The trace divides its magnitude
// by the same fm::kG0, so achieved_g and g_available are in the same unit,
// g. It is lateral g, not total g: an unguided round that pulls no lift
// (test_round) reads 0 for its whole flight, honestly.
//
// The seeker honesty rule. MunitionSeeker does hold signal and threshold
// (guidance.hpp), so the trace dumps the real values when the munition has a
// seeker. When it does not — test_round has none — the three seeker columns
// are nan, not zero: nan means "this munition has no seeker", and the reader
// takes a nan seeker_state as that marker. has_seeker is the only Row field
// the CSV does not carry verbatim; it is recoverable from the marker, so the
// round-trip is exact (the writer normalises the three seeker columns to the
// marker when has_seeker is false). No value is invented for a field the
// component does not hold.
//
// Numbers: doubles are written with 17 significant digits ({:.17g}), which
// round-trips any double exactly, so the reader compares with == — the same
// strong check the sweep acceptance uses. NaN is written as the literal
// "nan", explicit and platform-independent rather than whatever a
// platform's printf-family rendering of a NaN happens to be. Integers are
// decimal. The reader is strict: the header must match verbatim, every row
// must carry exactly the header's field count, and every field must parse
// whole (a double field is "nan" or a from_chars-exact number; the seeker
// state must be a whole 0..255). Any other problem is an error naming the
// line, never a silently skipped row.
#pragma once

#include <viper/fm/atmosphere.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/munition.hpp>

#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <format>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::trace {

// The sampling cadence: the plan's "every 10 ticks". A row is written for a
// live munition only when the absolute tick the row describes is a multiple
// of this (tick % kTraceEveryTicks == 0 — the runner's convention: the tick
// that just ran). The sim runs at 400 Hz, so this samples at 40 Hz: the
// plan's deliberate choice for a file a human reads when a scenario fails,
// ~10x smaller than a per-tick dump. The cadence is the caller's to apply —
// the runner and the acceptance test both gate their row collection on
// tick % kTraceEveryTicks == 0 — and the convention is the absolute tick, not
// a per-munition counter: a munition fired at a tick that is not a multiple
// of the cadence has no row at its fire tick; its first row is at the next
// multiple.
inline constexpr std::uint64_t kTraceEveryTicks = 10;

// The CSV header row, in column order; the reader requires it verbatim.
inline constexpr std::string_view kHeader =
    "tick,time_s,munition,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,"
    "command_g,achieved_g,g_available,seeker_state,seeker_signal,seeker_threshold";

// The column names, for the reader's error messages (same order as kHeader).
inline constexpr std::string_view kColumns[] = {
    "tick",       "time_s",      "munition",     "pos_x",         "pos_y",
    "pos_z",      "vel_x",       "vel_y",        "vel_z",         "command_g",
    "achieved_g", "g_available", "seeker_state", "seeker_signal", "seeker_threshold",
};
inline constexpr std::size_t kColumnCount = 15;
static_assert(std::size(kColumns) == kColumnCount);

// One trace row: the (tick, munition) pair's flyout state. The in-memory
// shape; the CSV carries every field except has_seeker, which the nan marker
// on the seeker columns encodes (see the header note).
struct Row {
    std::uint64_t tick = 0;      // the tick that ran (the runner's convention)
    double time_s = 0.0;         // tick × sim::kTickSeconds
    std::uint64_t munition = 0;  // the munition's SimId
    sim::Vec3 position{};        // ECEF, m
    sim::Vec3 velocity{};        // ECEF, m/s
    double command_g =
        std::numeric_limits<double>::quiet_NaN();  // |accel_command| / fm::kG0 — commanded lateral
                                                   // g; nan when the munition has no
                                                   // MunitionGuidance
    double achieved_g = 0.0;   // |accel_achieved| / fm::kG0 — achieved lateral g
    double g_available = 0.0;  // PointMass::g_available, g
    bool has_seeker = false;
    std::uint8_t seeker_state = 0;  // seeker_state::*; valid when has_seeker
    double seeker_signal = 0.0;     // nan when !has_seeker
    double seeker_threshold = 0.0;  // nan when !has_seeker
};

// One row from one munition's end-of-tick state. `guidance` is the
// munition's MunitionGuidance, or null when it has none — command_g is nan
// then: a munition with no guidance component has no commanded g to report
// (test_round: GuidanceKind::None). `seeker` is the munition's
// MunitionSeeker, or null when it has none — the seeker columns are nan then
// (and the signal/threshold fields are set to nan, so the Row is
// self-consistent: !has_seeker implies both are nan, the invariant the CSV
// writer normalises and the round-trip depends on). Pure arithmetic on the
// component's fields: no clock, no RNG, no state of its own.
[[nodiscard]] inline Row make_row(sim::Tick tick, std::uint64_t munition,
                                  const weapons::MunitionBody& body,
                                  const weapons::MunitionGuidance* guidance,
                                  const weapons::MunitionSeeker* seeker) noexcept {
    Row r;
    r.tick = tick;
    r.time_s = static_cast<double>(tick) * sim::kTickSeconds;
    r.munition = munition;
    r.position = body.s.ecef;
    r.velocity = body.s.velocity;
    r.command_g = guidance != nullptr ? sim::norm(guidance->accel_command) / fm::kG0
                                      : std::numeric_limits<double>::quiet_NaN();
    r.achieved_g = sim::norm(body.s.accel_achieved) / fm::kG0;
    r.g_available = body.s.g_available;
    if (seeker != nullptr) {
        r.has_seeker = true;
        r.seeker_state = seeker->state;
        r.seeker_signal = seeker->signal;
        r.seeker_threshold = seeker->threshold;
    } else {
        r.has_seeker = false;
        r.seeker_state = 0;  // meaningless; the CSV writes the nan marker
        r.seeker_signal = std::numeric_limits<double>::quiet_NaN();
        r.seeker_threshold = std::numeric_limits<double>::quiet_NaN();
    }
    return r;
}

// One double, exactly round-trippable: 17 significant digits, and NaN as the
// literal "nan" (explicit, so the text does not depend on a platform's
// rendering of a NaN).
[[nodiscard]] inline std::string format_double(double v) {
    if (std::isnan(v)) {
        return "nan";
    }
    return std::format("{:.17g}", v);
}

// One row as its CSV line (no newline). The seeker columns follow the
// has_seeker marker: the three nans when there is no seeker, the values
// otherwise (Row.make_row's invariant keeps this and the reader exact
// inverses for every Row the engine produces).
[[nodiscard]] inline std::string format_row(const Row& r) {
    std::string s;
    s.reserve(200);
    s += std::to_string(r.tick);
    s += ',';
    s += format_double(r.time_s);
    s += ',';
    s += std::to_string(r.munition);
    s += ',';
    s += format_double(r.position.x);
    s += ',';
    s += format_double(r.position.y);
    s += ',';
    s += format_double(r.position.z);
    s += ',';
    s += format_double(r.velocity.x);
    s += ',';
    s += format_double(r.velocity.y);
    s += ',';
    s += format_double(r.velocity.z);
    s += ',';
    s += format_double(r.command_g);
    s += ',';
    s += format_double(r.achieved_g);
    s += ',';
    s += format_double(r.g_available);
    if (r.has_seeker) {
        s += ',';
        s += format_double(static_cast<double>(r.seeker_state));
        s += ',';
        s += format_double(r.seeker_signal);
        s += ',';
        s += format_double(r.seeker_threshold);
    } else {
        s += ",nan,nan,nan";
    }
    return s;
}

// The writer: rows to a FILE* the caller owns (the runner opens the
// --trace file; the acceptance test opens its scratch file). A failed write
// is recorded, not thrown: failed() says so and the caller reports it by
// name (the runner's exit-2 path for a trace it could not write). rows()
// counts the rows written so far.
class Writer {
public:
    explicit Writer(std::FILE* f) noexcept : f_(f) {}
    Writer(const Writer&) = delete;
    Writer& operator=(const Writer&) = delete;

    bool write_header() { return write_line(kHeader); }

    // One row. Returns false when the write failed (recorded in failed());
    // a failed writer stays failed and writes nothing more, so a full disk
    // is reported once, at the end, rather than per row.
    bool write_row(const Row& row) {
        if (failed_) {
            return false;
        }
        if (write_line(format_row(row))) {
            ++rows_;
            return true;
        }
        return false;
    }

    [[nodiscard]] bool failed() const noexcept { return failed_; }
    [[nodiscard]] std::uint64_t rows() const noexcept { return rows_; }

private:
    bool write_line(std::string_view text) {
        if (std::fwrite(text.data(), 1, text.size(), f_) != text.size() ||
            std::fputc('\n', f_) == EOF) {
            failed_ = true;
            return false;
        }
        return true;
    }

    std::FILE* f_;
    bool failed_ = false;
    std::uint64_t rows_ = 0;
};

// A whole-field integer. The error names the column.
inline bool read_field_u64(std::string_view field, std::string_view name, std::uint64_t& out,
                           std::string& error) {
    const auto [ptr, ec] = std::from_chars(field.data(), field.data() + field.size(), out);
    if (ec != std::errc{} || ptr != field.data() + field.size()) {
        error = std::format("{}: \"{}\" is not an integer", name, field);
        return false;
    }
    return true;
}

// A whole-field double. "nan" is the not-applicable marker (allowed for
// every double column, uniformly: the writer only writes it where it means
// not-applicable — a munition's command_g when it has no MunitionGuidance,
// its seeker columns when it has no seeker — and a corrupt row that carries
// it elsewhere fails the caller's payload comparison instead of hiding).
inline bool read_field_double(std::string_view field, std::string_view name, double& out,
                              std::string& error) {
    if (field == "nan") {
        out = std::numeric_limits<double>::quiet_NaN();
        return true;
    }
    const auto [ptr, ec] = std::from_chars(field.data(), field.data() + field.size(), out);
    if (ec != std::errc{} || ptr != field.data() + field.size()) {
        error = std::format("{}: \"{}\" is not a number", name, field);
        return false;
    }
    return true;
}

// One line without its newline, or false at end of file. A final line
// without a newline still counts as a line. (The std::getline(FILE*) overload
// is C++23 and this repo is C++20; MSVC has no POSIX getline(3) either, so
// the reader carries its own.)
inline bool read_line(std::FILE* f, std::string& line) {
    line.clear();
    bool any = false;
    int c = 0;
    while ((c = std::fgetc(f)) != EOF) {
        any = true;
        if (c == '\n') {
            return true;
        }
        line += static_cast<char>(c);
    }
    return any;
}

// The reader: parse a whole trace file back into rows, in file order. Strict
// (see the header note): any problem — a wrong header, an empty line, a
// wrong field count, an unparseable field, a seeker state that is not a
// whole byte — is nullopt plus an error naming the line, never a silently
// dropped row. The caller decides what the rows mean (the acceptance test
// compares them against the run's expected rows); the reader keeps no state
// and enforces no order beyond the file's own.
[[nodiscard]] inline std::optional<std::vector<Row>> read_trace(std::FILE* f, std::string& error) {
    std::vector<Row> rows;
    std::vector<std::string_view> fields;
    std::string line;
    std::size_t line_no = 0;
    if (!read_line(f, line)) {
        error = "the file is empty: no trace header";
        return std::nullopt;
    }
    ++line_no;
    if (line != kHeader) {
        error = "line 1: not a trace file: the header does not match";
        return std::nullopt;
    }
    while (read_line(f, line)) {
        ++line_no;
        if (line.empty()) {
            error = "line " + std::to_string(line_no) + ": empty line";
            return std::nullopt;
        }
        fields.clear();
        const std::string_view text = line;  // views into the line, parsed before the next getline
        std::size_t start = 0;
        while (true) {
            const std::size_t comma = line.find(',', start);
            if (comma == std::string::npos) {
                fields.push_back(text.substr(start));
                break;
            }
            fields.push_back(text.substr(start, comma - start));
            start = comma + 1;
        }
        if (fields.size() != kColumnCount) {
            error = "line " + std::to_string(line_no) + ": " + std::to_string(fields.size()) +
                    " fields, expected " + std::to_string(kColumnCount);
            return std::nullopt;
        }
        Row r;
        if (!read_field_u64(fields[0], kColumns[0], r.tick, error) ||
            !read_field_double(fields[1], kColumns[1], r.time_s, error) ||
            !read_field_u64(fields[2], kColumns[2], r.munition, error) ||
            !read_field_double(fields[3], kColumns[3], r.position.x, error) ||
            !read_field_double(fields[4], kColumns[4], r.position.y, error) ||
            !read_field_double(fields[5], kColumns[5], r.position.z, error) ||
            !read_field_double(fields[6], kColumns[6], r.velocity.x, error) ||
            !read_field_double(fields[7], kColumns[7], r.velocity.y, error) ||
            !read_field_double(fields[8], kColumns[8], r.velocity.z, error) ||
            !read_field_double(fields[9], kColumns[9], r.command_g, error) ||
            !read_field_double(fields[10], kColumns[10], r.achieved_g, error) ||
            !read_field_double(fields[11], kColumns[11], r.g_available, error)) {
            error = "line " + std::to_string(line_no) + ": " + error;
            return std::nullopt;
        }
        double state = 0.0;
        if (!read_field_double(fields[12], kColumns[12], state, error)) {
            error = "line " + std::to_string(line_no) + ": " + error;
            return std::nullopt;
        }
        if (std::isnan(state)) {
            // The no-seeker marker: the munition had no seeker, so the state
            // is not carried and the signal/threshold are not applicable.
            r.has_seeker = false;
            r.seeker_state = 0;
            r.seeker_signal = std::numeric_limits<double>::quiet_NaN();
            r.seeker_threshold = std::numeric_limits<double>::quiet_NaN();
        } else {
            if (!(state >= 0.0 && state <= 255.0 && state == std::floor(state))) {
                error = std::format("line {}: {}: \"{}\" is not a seeker state byte", line_no,
                                    kColumns[12], fields[12]);
                return std::nullopt;
            }
            r.has_seeker = true;
            r.seeker_state = static_cast<std::uint8_t>(state);
        }
        if (!read_field_double(fields[13], kColumns[13], r.seeker_signal, error) ||
            !read_field_double(fields[14], kColumns[14], r.seeker_threshold, error)) {
            error = "line " + std::to_string(line_no) + ": " + error;
            return std::nullopt;
        }
        rows.push_back(r);
    }
    return rows;
}

}  // namespace viper::trace