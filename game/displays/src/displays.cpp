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

// Side of OSB n (1..20): 0 top, 1 right, 2 bottom, 3 left; and its place
// 0..4 along that side, left to right or top to bottom.
void osb_place(int n, int& side, int& place) noexcept {
    const int i = std::clamp(n, 1, kOsbCount) - 1;
    side = i / 5;
    const int k = i % 5;
    place = (side == 2 || side == 3) ? 4 - k : k;  // bottom and left count backwards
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
    for (int i = 0; i < 3; ++i) {
        Osb& b = page.osb[static_cast<std::size_t>(13 - i)];  // OSB 14, 13, 12
        b.label = formats[static_cast<std::size_t>(i)];
        b.selected = i == selected;
    }
    Picture p = mfd(page);
    p.text(0.5 * kMfdSize, 0.5 * kMfdSize + 4.0, centre, 8.0, 0.5);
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

}  // namespace viper::displays
