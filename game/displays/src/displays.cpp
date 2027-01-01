#include <viper/displays/displays.hpp>
#include <viper/hud/hud.hpp>

#include <algorithm>
#include <cmath>
#include <format>

namespace viper::displays {

namespace {

constexpr double kLabelHeight = 3.6;  // mm
constexpr double kEdge = 3.0;         // mm from the edge to the side labels
// Button centres along an edge, as a share of its length.
constexpr std::array<double, 5> kAlong = {0.18, 0.34, 0.50, 0.66, 0.82};

constexpr double kPi = 3.14159265358979323846;

// The FCR raster (mm): a circle with cross-hairs, centred in the content
// area between the OSB labels, and the blip's box half size.
constexpr double kFcrCentreX = 0.5 * kMfdSize;
constexpr double kFcrCentreY = 53.0;
constexpr double kFcrRadius = 27.0;
constexpr int kFcrSegments = 48;
constexpr double kBlipHalf = 1.2;

// Side of OSB n (1..20): 0 top, 1 right, 2 bottom, 3 left; and its place
// 0..4 along that side, left to right or top to bottom.
void osb_place(int n, int& side, int& place) noexcept {
    const int i = std::clamp(n, 1, kOsbCount) - 1;
    side = i / 5;
    const int k = i % 5;
    place = (side == 2 || side == 3) ? 4 - k : k;  // bottom and left count backwards
}

// The three formats on OSBs 14, 13 and 12 (the bottom row's middle), the
// one shown selected — the format row the placeholder and the FCR page
// share, in one place so the two cannot drift (review 189).
void format_buttons(MfdPage& page, const std::array<std::string, 3>& formats, int selected) {
    for (int i = 0; i < 3; ++i) {
        Osb& b = page.osb[static_cast<std::size_t>(13 - i)];  // OSB 14, 13, 12
        b.label = formats[static_cast<std::size_t>(i)];
        b.selected = i == selected;
    }
}

}  // namespace

void Picture::text(double x, double y, std::string_view s, double h, double anchor, Colour c) {
    // The HUD font is in (az right, el up): draw at (x, -y) and flip back.
    std::vector<hud::Segment> segs;
    hud::text(segs, {x, -y}, std::string(s), h, anchor);
    for (const hud::Segment& g : segs) {
        lines.push_back({g.a.az, -g.a.el, g.b.az, -g.b.el, c});
    }
}

void Picture::rect(double x0, double y0, double x1, double y1, Colour c) {
    lines.push_back({x0, y0, x1, y0, c});
    lines.push_back({x1, y0, x1, y1, c});
    lines.push_back({x1, y1, x0, y1, c});
    lines.push_back({x0, y1, x0, y0, c});
}

LabelPos osb_label_pos(int n) noexcept {
    int side = 0;
    int place = 0;
    osb_place(n, side, place);
    const double along = kAlong[static_cast<std::size_t>(place)] * kMfdSize;
    switch (side) {
        case 0: return {along, kEdge + 0.5 * kLabelHeight};
        case 1: return {kMfdSize - kEdge, along};
        case 2: return {along, kMfdSize - kEdge - 0.5 * kLabelHeight};
        default: return {kEdge, along};
    }
}

Picture mfd(const MfdPage& page) {
    Picture p{kMfdSize, kMfdSize, {}};
    for (int n = 1; n <= kOsbCount; ++n) {
        const Osb& b = page.osb[static_cast<std::size_t>(n - 1)];
        if (b.label.empty()) {
            continue;
        }
        int side = 0;
        int place = 0;
        osb_place(n, side, place);
        const LabelPos c = osb_label_pos(n);
        // Top and bottom labels are centred on their button, side labels
        // start at the edge.
        const double anchor = side == 1 ? 1.0 : (side == 3 ? 0.0 : 0.5);
        const double baseline = c.y + 0.5 * kLabelHeight;
        p.text(c.x, baseline, b.label, kLabelHeight, anchor);
        if (b.selected) {
            const double w = hud::text_width(b.label, kLabelHeight);
            const double x0 = c.x - anchor * w;
            p.rect(x0 - 0.8, baseline - kLabelHeight - 0.8, x0 + w + 0.8, baseline + 0.8);
        }
    }
    return p;
}

Picture mfd_placeholder(const std::array<std::string, 3>& formats, int selected,
                        std::string_view centre) {
    MfdPage page;
    format_buttons(page, formats, selected);
    Picture p = mfd(page);
    p.text(0.5 * kMfdSize, 0.5 * kMfdSize + 4.0, centre, 8.0, 0.5);
    return p;
}

Picture fcr_page(const FcrInput& in) {
    // The format buttons as the placeholder's: FCR selected.
    MfdPage page;
    const std::array<std::string, 3> formats{"FCR", "TEST", "DTE"};
    format_buttons(page, formats, 0);
    Picture p = mfd(page);

    // The mode, upper left: a Track is the lock in this slice — the input
    // carries no separate lock flag (review 189) — so the label reads LOCK
    // for a track and SEARCH without one. The raster's range scale, upper
    // right.
    p.text(kEdge + 4.0, 17.0, in.has_track ? "LOCK" : "SEARCH", 4.0);
    p.text(kMfdSize - kEdge - 4.0, 17.0, std::format("{:.0f} NM", kFcrRangeScaleNm), 4.0, 1.0);

    // The raster: a circle with cross-hairs. A crude 360 deg PPI, not the
    // F-16's +-60 deg B-scope — plausible enough for the slice, not a
    // fidelity claim (review 189).
    const auto seg = [&p](double x0, double y0, double x1, double y1) {
        p.lines.push_back({x0, y0, x1, y1, kGreen});
    };
    for (int i = 0; i < kFcrSegments; ++i) {
        const double a0 = 2.0 * kPi * i / kFcrSegments;
        const double a1 = 2.0 * kPi * (i + 1) / kFcrSegments;
        seg(kFcrCentreX + kFcrRadius * std::cos(a0), kFcrCentreY + kFcrRadius * std::sin(a0),
            kFcrCentreX + kFcrRadius * std::cos(a1), kFcrCentreY + kFcrRadius * std::sin(a1));
    }
    seg(kFcrCentreX - kFcrRadius, kFcrCentreY, kFcrCentreX + kFcrRadius, kFcrCentreY);
    seg(kFcrCentreX, kFcrCentreY - kFcrRadius, kFcrCentreX, kFcrCentreY + kFcrRadius);

    if (in.has_track) {
        // The blip: bearing 0 ahead (up the raster), right +; the range on
        // the fixed scale, clamped to the raster's edge.
        double brg = std::fmod(in.bearing_deg, 360.0);
        if (brg < 0.0) {
            brg += 360.0;
        }
        const double r = std::min(in.range_nm / kFcrRangeScaleNm, 1.0) * kFcrRadius;
        const double bx = kFcrCentreX + r * std::sin(brg * kPi / 180.0);
        const double by = kFcrCentreY - r * std::cos(brg * kPi / 180.0);
        p.rect(bx - kBlipHalf, by - kBlipHalf, bx + kBlipHalf, by + kBlipHalf, kWhite);
        // The track's bearing and range, under the raster. The bearing is
        // printed rounded to a degree, 359.6 wrapping to 000 as the HUD's
        // heading readout does (review 189).
        const int brg_deg = static_cast<int>(std::lround(brg)) % 360;
        p.text(kFcrCentreX, 90.0, std::format("BRG {:03d}  {:.1f} NM", brg_deg, in.range_nm),
               kLabelHeight, 0.5);
    }
    return p;
}

Picture ded(const DedText& rows) {
    Picture p{kDedWidth, kDedHeight, {}};
    // A fixed grid: 24 columns across the active area with a small margin,
    // five rows down it.
    constexpr double kMargin = 2.0;
    constexpr double kAdvanceShare = 5.5 / 6.0;  // the font's advance per unit of height
    const double h = (kDedWidth - 2.0 * kMargin) / (kDedColumns * kAdvanceShare);
    const double row = (kDedHeight - 2.0 * kMargin) / kDedRows;
    for (int r = 0; r < kDedRows; ++r) {
        const std::string& s = rows[static_cast<std::size_t>(r)];
        const std::string cut = s.substr(0, std::min<std::size_t>(s.size(), kDedColumns));
        const double baseline = kMargin + row * (r + 0.5) + 0.5 * std::min(h, row * 0.8);
        p.text(kMargin, baseline, cut, std::min(h, row * 0.8));
    }
    return p;
}

DedText cni_page(const CniInput& in) {
    const auto s = static_cast<long long>(std::floor(std::fmod(in.seconds_of_day, 86400.0)));
    const long long t = s < 0 ? s + 86400 : s;
    DedText d;
    d[0] = std::format("UHF  {:6.2f}   STPT {:>3}", in.uhf_mhz, in.steerpoint);
    d[2] = std::format("VHF  {:<2}       {:02}:{:02}:{:02}", in.vhf_preset, t / 3600, t / 60 % 60,
                       t % 60);
    return d;
}

DedText steerpoint_page(int number, const mission::Steerpoint& s) {
    // Degrees and minutes to a thousandth, about two metres.
    const auto angle = [](double degrees, char positive, char negative, int width) {
        const long long all = std::llround(std::abs(degrees) * 60'000.0);
        return std::format("{} {:0{}} {:02}.{:03}", degrees < 0.0 ? negative : positive,
                           all / 60'000, width, all / 1000 % 60, all % 1000);
    };
    DedText d;
    d[0] = std::format("     STPT {:>3}", number);
    d[1] = "LAT  " + angle(s.lat_deg, 'N', 'S', 2);
    d[2] = "LNG  " + angle(s.lon_deg, 'E', 'W', 3);
    d[3] = std::format("ELEV {:.0f} FT", s.altitude_ft);
    d[4] = "TOS  " + (s.time_s ? mission::clock_text(*s.time_s) : "--:--:--");
    return d;
}

}  // namespace viper::displays
