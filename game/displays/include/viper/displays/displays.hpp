// F-16 cockpit display pages, first version (crude-fight slice, S9): the
// frame every MFD page shares (labels by its 20 option select buttons), the
// FCR page with the radar's track, and the DED's five lines of 24
// characters, with placeholder pages until the real ones come. Layouts
// follow public descriptions and photos of the F-16's displays; positions
// and sizes are estimates.
//
// A picture is a list of lines in millimetres on the screen's active area,
// from its top-left corner: x right, y down. The renderer draws it into the
// display's image (render::DisplayPicture). Text uses the HUD's stroke font.
//
// Everything here is pure: the same input gives the same lines.
#pragma once

#include <viper/mission/route.hpp>

#include <array>
#include <string>
#include <string_view>
#include <vector>

namespace viper::displays {

struct Colour {
    float r = 0.0F, g = 0.0F, b = 0.0F;  // linear, 1: the display's full luminance
};

inline constexpr Colour kGreen{0.2F, 1.0F, 0.3F};
inline constexpr Colour kWhite{1.0F, 1.0F, 1.0F};

struct Line {
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;  // mm
    Colour colour = kGreen;
};

struct Picture {
    double width = 0.0;  // mm
    double height = 0.0;
    std::vector<Line> lines;

    // Text with its baseline-left corner at (x, y) (anchor 0 left, 0.5
    // centre, 1 right), `height` mm tall.
    void text(double x, double y, std::string_view s, double height, double anchor = 0.0,
              Colour colour = kGreen);
    void rect(double x0, double y0, double x1, double y1, Colour colour = kGreen);
};

// --- MFD ---------------------------------------------------------------------

inline constexpr double kMfdSize = 101.6;  // active area, mm (4 in square)
inline constexpr int kOsbCount = 20;

// Option select buttons are numbered clockwise from the top left: 1-5 along
// the top (left to right), 6-10 down the right side, 11-15 along the bottom
// (right to left), 16-20 up the left side.
struct Osb {
    std::string label;      // up to a few characters; empty: none
    bool selected = false;  // boxed (the real display inverts it)
};

struct MfdPage {
    std::array<Osb, kOsbCount> osb;  // [0] is OSB 1
};

// Where OSB n's label is centred (mm), n = 1..20.
struct LabelPos {
    double x = 0.0, y = 0.0;
};
[[nodiscard]] LabelPos osb_label_pos(int n) noexcept;

// The page frame: every OSB label. Page content is added to the result.
[[nodiscard]] Picture mfd(const MfdPage& page);

// The three formats on OSBs 14, 13 and 12 (the bottom row's middle), the
// one shown selected, and the page name large in the middle: the
// placeholder for pages not built yet.
[[nodiscard]] Picture mfd_placeholder(const std::array<std::string, 3>& formats, int selected,
                                      std::string_view centre);

// --- FCR ---------------------------------------------------------------------

// The radar picture of its track (row 19, crude-fight slice): the relative
// bearing and slant range of the radar's Track, and whether it holds one.
// In this slice a Track is the lock — there is no separate lock flag — so
// the mode label reads LOCK for a track (review 189). No track: the page
// shows the search state; in game the radar is always on, and the STBY
// placeholder belongs to the testbed, not to this page.
struct FcrInput {
    bool has_track = false;
    double bearing_deg = 0.0;  // relative bearing to the target, 0 ahead, right +
    double range_nm = 0.0;     // slant range, NM
};

// The raster's fixed range scale, NM: the blip sits at range/scale of the
// raster's radius, clamped to the edge.
inline constexpr double kFcrRangeScaleNm = 40.0;

// The FCR page: the frame with the FCR format selected, a raster with the
// track's blip on it, the mode (LOCK or SEARCH) and, with a track, its
// bearing and range.
[[nodiscard]] Picture fcr_page(const FcrInput& in);

// --- DED ---------------------------------------------------------------------

inline constexpr int kDedColumns = 24;
inline constexpr int kDedRows = 5;
inline constexpr double kDedWidth = 80.0;  // active area, mm (estimate)
inline constexpr double kDedHeight = 28.0;

using DedText = std::array<std::string, kDedRows>;

// Each row on the fixed character grid; characters past column 24 are cut.
[[nodiscard]] Picture ded(const DedText& rows);

// The CNI page (the DED's default): radios, steerpoint, time.
struct CniInput {
    double uhf_mhz = 242.0;
    int vhf_preset = 1;
    int steerpoint = 1;
    double seconds_of_day = 0.0;  // UTC (the system time)
};
[[nodiscard]] DedText cni_page(const CniInput& in);

// The page about a steerpoint: its position, altitude and planned time (dashes without one).
// No public source shows the real one, so the layout is ours.
[[nodiscard]] DedText steerpoint_page(int number, const mission::Steerpoint& s);

}  // namespace viper::displays
