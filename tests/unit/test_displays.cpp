// Cockpit display pages (S9): the MFD frame puts labels by their buttons,
// pictures stay on the screen, and the DED keeps to its 24 x 5 grid.
#include "test_harness.hpp"

#include <viper/displays/displays.hpp>

#include <algorithm>
#include <cstddef>
#include <utility>

using namespace viper;

namespace {

bool inside(const displays::Picture& p) {
    return std::all_of(p.lines.begin(), p.lines.end(), [&](const displays::Line& l) {
        return std::min({l.x0, l.x1, l.y0, l.y1}) >= 0.0 && std::max(l.x0, l.x1) <= p.width &&
               std::max(l.y0, l.y1) <= p.height;
    });
}

}  // namespace

VIPER_TEST("displays: OSB labels sit by their buttons, clockwise from the top left") {
    using displays::kMfdSize;
    using displays::osb_label_pos;
    CHECK(osb_label_pos(1).y < 10.0 && osb_label_pos(1).x < osb_label_pos(5).x);
    CHECK(osb_label_pos(6).x > kMfdSize - 10.0 && osb_label_pos(6).y < osb_label_pos(10).y);
    CHECK(osb_label_pos(11).y > kMfdSize - 10.0 && osb_label_pos(11).x > osb_label_pos(15).x);
    CHECK(osb_label_pos(16).x < 10.0 && osb_label_pos(16).y > osb_label_pos(20).y);
    CHECK(osb_label_pos(13).x == 0.5 * kMfdSize);  // the bottom row's middle
}

VIPER_TEST("displays: placeholder MFD page stays on the screen, selected format boxed") {
    const displays::Picture a = displays::mfd_placeholder({"FCR", "TEST", "DTE"}, 0, "STBY");
    const displays::Picture b = displays::mfd_placeholder({"FCR", "TEST", "DTE"}, -1, "STBY");
    CHECK(!a.lines.empty() && inside(a));
    CHECK(a.lines.size() == b.lines.size() + 4);  // the box round FCR
    // Pure: the same input, the same lines.
    const displays::Picture c = displays::mfd_placeholder({"FCR", "TEST", "DTE"}, 0, "STBY");
    CHECK(c.lines.size() == a.lines.size() && c.lines.back().x0 == a.lines.back().x0);
}

// Row 19 (crude-fight slice): the FCR page — the raster with the track's
// blip at its bearing and range, the mode and the track data. Pure, on the
// screen. The blip's geometry is checked by relations (the raster centre is
// where the zero-range blip sits, level with the bearing-90 blip), not
// against the page's internal constants.
VIPER_TEST("displays: the FCR page's blip sits at the track's bearing and range") {
    // The blip: the white box; the centroid of its corners.
    const auto blip = [](const displays::Picture& p) {
        double sx = 0.0, sy = 0.0;
        int n = 0;
        for (const displays::Line& l : p.lines) {
            if (l.colour.r == 1.0F && l.colour.g == 1.0F && l.colour.b == 1.0F) {
                sx += l.x0 + l.x1;
                sy += l.y0 + l.y1;
                n += 2;
            }
        }
        CHECK(n == 8);  // one box
        return std::pair{sx / n, sy / n};
    };
    displays::FcrInput ahead;
    ahead.has_track = true;
    ahead.bearing_deg = 0.0;
    ahead.range_nm = 20.0;  // half the raster's scale
    displays::FcrInput right = ahead;
    right.bearing_deg = 90.0;
    displays::FcrInput behind = ahead;
    behind.bearing_deg = 180.0;
    displays::FcrInput left = ahead;
    left.bearing_deg = -90.0;  // wraps to 270
    displays::FcrInput edge = right;
    edge.range_nm = displays::kFcrRangeScaleNm;  // clamped to the raster's edge
    displays::FcrInput centre = ahead;
    centre.range_nm = 0.0;

    const displays::Picture pa = displays::fcr_page(ahead);
    const displays::Picture pr = displays::fcr_page(right);
    const displays::Picture pb = displays::fcr_page(behind);
    const displays::Picture pl = displays::fcr_page(left);
    const displays::Picture pe = displays::fcr_page(edge);
    const displays::Picture pc = displays::fcr_page(centre);
    for (const displays::Picture* p : {&pa, &pr, &pb, &pl, &pe, &pc}) {
        CHECK(!p->lines.empty() && inside(*p));
    }
    const auto [ax, ay] = blip(pa);
    const auto [rx, ry] = blip(pr);
    const auto [bx, by] = blip(pb);
    const auto [lx, ly] = blip(pl);
    const auto [ex, ey] = blip(pe);
    const auto [cx2, cy2] = blip(pc);
    const double mx = 0.5 * displays::kMfdSize;
    // The raster centre: where the zero-range blip sits, on the centre line.
    CHECK(std::abs(cx2 - mx) < 0.01 && std::abs(cy2 - ry) < 0.01);
    // Ahead: above the centre, on the centre line. Right: right of it, level
    // with the centre. Behind: below. Left (-90 wraps): left of it.
    CHECK(std::abs(ax - mx) < 0.01 && ay < ry);
    CHECK(rx > mx && std::abs(ry - cy2) < 0.01);
    CHECK(std::abs(bx - mx) < 0.01 && by > ry);
    CHECK(lx < mx && std::abs(ly - cy2) < 0.01);
    // The bearings mirror across the centre line.
    CHECK(std::abs((rx - mx) - (mx - lx)) < 0.01);
    // Range: at bearing 90 the blip sits right of the centre, so the edge
    // blip (full scale) is twice as far right as the half-scale one, level
    // with the centre; the zero-range blip is the centre.
    CHECK(std::abs(ey - cy2) < 0.01 && ex > rx);
    CHECK(std::abs((ex - cx2) - 2.0 * (rx - cx2)) < 0.01);
    // Pure: the same input, the same lines.
    const displays::Picture again = displays::fcr_page(ahead);
    CHECK(again.lines.size() == pa.lines.size());
    for (std::size_t i = 0; i < pa.lines.size(); ++i) {
        CHECK(again.lines[i].x0 == pa.lines[i].x0 && again.lines[i].y1 == pa.lines[i].y1);
    }
}

// The FCR page without a track: the search state — the raster, no blip and
// no track data.
VIPER_TEST("displays: the FCR page without a track shows the search state") {
    displays::FcrInput in;  // no track
    const displays::Picture p = displays::fcr_page(in);
    CHECK(!p.lines.empty() && inside(p));
    for (const displays::Line& l : p.lines) {
        CHECK(!(l.colour.r == 1.0F && l.colour.g == 1.0F && l.colour.b == 1.0F));
    }
    displays::FcrInput tracked;
    tracked.has_track = true;
    tracked.range_nm = 20.0;
    CHECK(p.lines.size() < displays::fcr_page(tracked).lines.size());
}

VIPER_TEST("displays: DED CNI page fits the 24 x 5 grid") {
    displays::CniInput in;
    in.seconds_of_day = 13 * 3600 + 4 * 60 + 5.9;
    const displays::DedText t = displays::cni_page(in);
    for (const std::string& row : t) {
        CHECK(row.size() <= static_cast<std::size_t>(displays::kDedColumns));
    }
    CHECK(t[0].find("242.00") != std::string::npos && t[0].find("STPT") != std::string::npos);
    CHECK(t[2].find("13:04:05") != std::string::npos);
    in.seconds_of_day = -1.0;  // wraps to the day before
    CHECK(displays::cni_page(in)[2].find("23:59:59") != std::string::npos);
    const displays::Picture p = displays::ded(t);
    CHECK(!p.lines.empty() && inside(p));
    // Characters past column 24 are cut.
    displays::DedText long_row;
    long_row[0] = std::string(30, '8');
    displays::DedText exact;
    exact[0] = std::string(24, '8');
    CHECK(displays::ded(long_row).lines.size() == displays::ded(exact).lines.size());
}

VIPER_TEST("displays: the DED's page about a steerpoint") {
    viper::mission::Steerpoint s;
    s.lat_deg = 36.97;
    s.lon_deg = -116.6;
    s.altitude_ft = 14'000.0;
    s.time_s = 18 * 3600 + 50 * 60;
    const displays::DedText page = displays::steerpoint_page(9, s);
    CHECK(page[0] == "     STPT   9");
    CHECK(page[1] == "LAT  N 36 58.200");
    CHECK(page[2] == "LNG  W 116 36.000");
    CHECK(page[3] == "ELEV 14000 FT");
    CHECK(page[4] == "TOS  18:50:00");
    for (const std::string& row : page) {
        CHECK(row.size() <= displays::kDedColumns);
    }
    CHECK(inside(displays::ded(page)));
    s.lat_deg = -5.99999999;  // no 60 minutes
    s.lon_deg = 7.5;
    s.time_s.reset();
    const displays::DedText other = displays::steerpoint_page(12, s);
    CHECK(other[1] == "LAT  S 06 00.000");
    CHECK(other[2] == "LNG  E 007 30.000");
    CHECK(other[4] == "TOS  --:--:--");
}
