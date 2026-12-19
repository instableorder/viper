// Cockpit display pages (S9): the MFD frame puts labels by their buttons,
// pictures stay on the screen, and the DED keeps to its 24 x 5 grid.
#include "test_harness.hpp"

#include <viper/displays/displays.hpp>

#include <algorithm>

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
