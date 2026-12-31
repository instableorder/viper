#include <viper/hud/hud.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <format>

namespace viper::hud {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = 180.0 / kPi;
constexpr double kRad = kPi / 180.0;
constexpr double kTextHeight = 0.5;  // deg

// Layout (deg). See hud.hpp: approximations from public descriptions. The
// fixed symbols stay inside the glass of the F-16C cockpit model as seen from
// its design eye: at least 6.3 deg to each side, from 8 deg up to 12 deg down.
constexpr double kScaleCentreEl = -3.5;   // airspeed and altitude scales
constexpr double kScaleHalfHeight = 2.6;  // visible part of each scale
constexpr double kSpeedLineAz = -3.2;     // airspeed scale (ticks to the left)
constexpr double kAltLineAz = 3.2;        // altitude scale (ticks to the right)
constexpr double kDegPerKnot = 0.04;      // 10 kt per 0.4 deg
constexpr double kDegPerFoot = 0.004;     // 100 ft per 0.4 deg
constexpr double kValueGap = 0.2;         // from a scale's line to its digital value's box
constexpr double kBoxPad = 0.1;           // between a box's sides and its text
constexpr double kBoxHalfHeight = 0.4;
constexpr double kHeadingEl = -9.2;  // heading scale
constexpr double kDegPerHeadingDeg = 0.2;
constexpr double kHeadingHalfWidth = 3.0;
constexpr double kNumbersAz = -5.8;  // left edge of the g, Mach and AoA numbers
constexpr double kCueRightAz =
    6.2;  // right edge of the LOCK and SHOOT boxes and the steering's numbers
constexpr double kLockEl = 0.9;
constexpr double kShootEl = 2.0;
constexpr double kLadderGap = 1.1;    // from the ladder centre to a rung's inner end
constexpr double kLadderOuter = 2.2;  // to its outer end
constexpr double kHorizonOuter = 14.0;
// Steering, see hud.hpp. As on a public HUD tape of an F-16: the circle and its tail,
// their size, how far from the marker, along the horizon, and where the tail points. From
// a public report on the F-16's HUD (ASC-TR-93-5003): that it says how far to roll, the
// diamond, and what the numbers look like. Ours is kCueFullRoll, and the bank that
// mission::steer_to() asks for.
constexpr double kCueReach = 2.7;      // farthest from the marker
constexpr double kCueFullRoll = 15.0;  // degrees to roll that take it there
constexpr double kCueRadius = 0.19;
constexpr double kCueTail = 0.75;
constexpr double kDiamondHalf = 0.35;
constexpr double kTimeToGoEl = -7.1;  // baselines
constexpr double kDistanceEl = -7.9;
constexpr double kGlassSide = 6.3;  // of the glass, for the cue; see above
constexpr double kGlassTop = 8.0;
constexpr double kGlassBottom = -12.0;
constexpr double kBracketTop = 11.0;  // gear-down AoA bracket, deg AoA
constexpr double kBracketBottom = 15.0;

void line(std::vector<Segment>& out, double az0, double el0, double az1, double el1) {
    out.push_back({{az0, el0}, {az1, el1}});
}

void circle(std::vector<Segment>& out, Point c, double r, int n) {
    for (int i = 0; i < n; ++i) {
        const double a0 = 2.0 * kPi * i / n;
        const double a1 = 2.0 * kPi * (i + 1) / n;
        line(out, c.az + r * std::cos(a0), c.el + r * std::sin(a0), c.az + r * std::cos(a1),
             c.el + r * std::sin(a1));
    }
}

void box(std::vector<Segment>& out, double az0, double el0, double az1, double el1) {
    line(out, az0, el0, az1, el0);
    line(out, az1, el0, az1, el1);
    line(out, az1, el1, az0, el1);
    line(out, az0, el1, az0, el0);
}

// Segment between two body directions, as HUD angles (short: straight).
void world_line(std::vector<Segment>& out, const sim::Vec3& a, const sim::Vec3& b) {
    if (a.x <= 0.05 || b.x <= 0.05) {
        return;  // behind or beside the pilot: never in the HUD field
    }
    out.push_back({angles(a), angles(b)});
}

// "001:43".
std::string time_to_go_text(double seconds) {
    const auto s = static_cast<int>(std::min(seconds, 999.0 * 60.0 + 59.0));
    return std::format("{:03}:{:02}", s / 60, s % 60);
}

void steering_cue(std::vector<Segment>& out, Point at, double off_nose_deg) {
    circle(out, at, kCueRadius, 12);
    const double right = std::sin(off_nose_deg * kRad);
    const double up = std::cos(off_nose_deg * kRad);
    constexpr double kEnd = kCueRadius + kCueTail;
    line(out, at.az + kCueRadius * right, at.el + kCueRadius * up, at.az + kEnd * right,
         at.el + kEnd * up);
}

void diamond(std::vector<Segment>& out, Point at) {
    line(out, at.az - kDiamondHalf, at.el, at.az, at.el + kDiamondHalf);
    line(out, at.az, at.el + kDiamondHalf, at.az + kDiamondHalf, at.el);
    line(out, at.az + kDiamondHalf, at.el, at.az, at.el - kDiamondHalf);
    line(out, at.az, at.el - kDiamondHalf, at.az - kDiamondHalf, at.el);
}

int round_to(double v, int step) {
    return static_cast<int>(std::lround(v / step)) * step;
}

}  // namespace

sim::Vec3 direction(Point p) noexcept {
    const double az = p.az * kRad;
    const double el = p.el * kRad;
    return {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), -std::sin(el)};
}

Point angles(const sim::Vec3& d) noexcept {
    return {std::atan2(d.y, d.x) * kDeg, std::atan2(-d.z, std::hypot(d.x, d.y)) * kDeg};
}

TargetBearingRange target_bearing_range(const sim::Vec3& ecef, const sim::Quat& attitude,
                                        const sim::Vec3& target_ecef) noexcept {
    const sim::Vec3 offset = target_ecef - ecef;
    return {sim::rotate(sim::conjugate(attitude), offset),
            sim::to_nautical_miles(sim::Length{sim::norm(offset)})};
}

Frame build(const Input& in, const Field& field) {
    Frame f;
    f.field = field;
    std::vector<Segment>& L = f.lines;

    // --- readouts ---------------------------------------------------------------
    Readouts& r = f.readouts;
    r.airspeed_kt = static_cast<int>(std::lround(sim::to_knots(sim::Speed{in.cas})));
    r.altitude_ft = round_to(sim::to_feet(sim::Length{in.altitude}), 10);
    double hdg = std::fmod(in.heading * kDeg, 360.0);
    if (hdg < 0.0) {
        hdg += 360.0;
    }
    r.heading_deg = static_cast<int>(std::lround(hdg)) % 360;
    r.mach = static_cast<double>(std::lround(in.mach * 100.0)) / 100.0;
    r.g = static_cast<double>(std::lround(in.nz * 10.0)) / 10.0;
    r.alpha = static_cast<double>(std::lround(in.alpha_deg * 10.0)) / 10.0;

    // --- frames -----------------------------------------------------------------
    const sim::geo::Geodetic g = sim::geo::to_geodetic(in.ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Quat to_body = sim::conjugate(in.attitude);
    const auto ned_to_body = [&](double n, double e, double d) {
        return sim::rotate(to_body, ned.north * n + ned.east * e + ned.down * d);
    };

    // --- flight path marker -----------------------------------------------------
    const sim::Vec3 vb = sim::rotate(to_body, in.velocity);
    if (sim::norm(vb) > 5.0 && vb.x > 0.0) {
        f.fpm = angles(vb);
    } else {
        f.fpm = {0.0, 0.0};  // standing still: on the boresight
    }
    Point fpm = f.fpm;
    fpm.az = std::clamp(fpm.az, field.az_min + 2.0, field.az_max - 2.0);
    fpm.el = std::clamp(fpm.el, field.el_min + 1.0, field.el_max - 1.0);
    constexpr double kFpmR = 0.35;
    circle(L, fpm, kFpmR, 16);
    line(L, fpm.az - kFpmR, fpm.el, fpm.az - 3 * kFpmR, fpm.el);
    line(L, fpm.az + kFpmR, fpm.el, fpm.az + 3 * kFpmR, fpm.el);
    line(L, fpm.az, fpm.el + kFpmR, fpm.az, fpm.el + 2 * kFpmR);

    // --- boresight (gun cross) -------------------------------------------------------
    line(L, -0.6, 0.0, -0.2, 0.0);
    line(L, 0.2, 0.0, 0.6, 0.0);
    line(L, 0.0, 0.2, 0.0, 0.6);
    line(L, 0.0, -0.2, 0.0, -0.6);

    // --- pitch ladder, conformal, centred on the flight path's track ------------------
    const sim::Vec3 v_ned{sim::dot(in.velocity, ned.north), sim::dot(in.velocity, ned.east),
                          sim::dot(in.velocity, ned.down)};
    const double track =
        std::hypot(v_ned.x, v_ned.y) > 5.0 ? std::atan2(v_ned.y, v_ned.x) : in.heading;
    const double ct = std::cos(track);
    const double st = std::sin(track);
    // A rung at pitch angle th, from lateral angle s0 to s1 (deg) off the centre.
    const auto rung_point = [&](double th_deg, double s_deg) {
        const double th = th_deg * kRad;
        const double s = std::tan(s_deg * kRad);
        const sim::Vec3 c{std::cos(th) * ct, std::cos(th) * st, -std::sin(th)};
        const sim::Vec3 right{-st, ct, 0.0};
        const sim::Vec3 d = sim::normalized(c + right * s);
        return ned_to_body(d.x, d.y, d.z);
    };
    {
        const sim::Vec3 h = rung_point(0.0, 0.0);
        f.horizon = angles(h);
    }
    // Horizon: a long line with a gap at the centre.
    for (const double side : {-1.0, 1.0}) {
        world_line(L, rung_point(0.0, side * kLadderGap), rung_point(0.0, side * kHorizonOuter));
    }
    for (int th = -85; th <= 85; th += 5) {
        if (th == 0) {
            continue;
        }
        const Point centre = angles(rung_point(th, 0.0));
        if (centre.el < field.el_min - 6.0 || centre.el > field.el_max + 6.0 ||
            rung_point(th, 0.0).x <= 0.1) {
            continue;
        }
        const double tip = th > 0 ? -0.6 : 0.6;  // tips point towards the horizon
        for (const double side : {-1.0, 1.0}) {
            const double s0 = side * kLadderGap;
            const double s1 = side * kLadderOuter;
            if (th > 0) {
                world_line(L, rung_point(th, s0), rung_point(th, s1));
            } else {
                // Dashed below the horizon: three dashes.
                const double seg = (s1 - s0) / 5.0;
                for (int k = 0; k < 5; k += 2) {
                    world_line(L, rung_point(th, s0 + seg * k), rung_point(th, s0 + seg * (k + 1)));
                }
            }
            world_line(L, rung_point(th, s1), rung_point(th + tip, s1));
            // Number beyond the outer end, upright in the HUD.
            const Point end = angles(rung_point(th, s1 + side * 0.15));
            text(L, {end.az, end.el - kTextHeight * 0.5}, std::to_string(std::abs(th)), kTextHeight,
                 side > 0 ? 0.0 : 1.0);
        }
    }

    // --- airspeed scale (left) ---------------------------------------------------------
    {
        const double kt = sim::to_knots(sim::Speed{in.cas});
        const double top = kScaleCentreEl + kScaleHalfHeight;
        const double bottom = kScaleCentreEl - kScaleHalfHeight;
        const int first =
            static_cast<int>(std::ceil((kt - kScaleHalfHeight / kDegPerKnot) / 10.0)) * 10;
        for (int v = std::max(first, 0); v <= kt + kScaleHalfHeight / kDegPerKnot; v += 10) {
            const double el = kScaleCentreEl + (v - kt) * kDegPerKnot;
            if (el < bottom || el > top) {
                continue;
            }
            const bool major = v % 50 == 0;
            line(L, kSpeedLineAz, el, kSpeedLineAz - (major ? 0.35 : 0.2), el);
            if (major && std::abs(el - kScaleCentreEl) > 0.7) {
                text(L, {kSpeedLineAz - 0.5, el - kTextHeight * 0.5}, std::to_string(v / 10),
                     kTextHeight, 1.0);
            }
        }
        line(L, kSpeedLineAz, bottom, kSpeedLineAz, top);
        // Caret and the digital value.
        line(L, kSpeedLineAz + 0.1, kScaleCentreEl, kSpeedLineAz + 0.4, kScaleCentreEl + 0.2);
        line(L, kSpeedLineAz + 0.1, kScaleCentreEl, kSpeedLineAz + 0.4, kScaleCentreEl - 0.2);
        const std::string s = std::to_string(r.airspeed_kt);
        const double w = text_width("0000", kTextHeight) + 2.0 * kBoxPad;
        const double right = kSpeedLineAz - kValueGap;
        box(L, right - w, kScaleCentreEl - kBoxHalfHeight, right, kScaleCentreEl + kBoxHalfHeight);
        text(L, {right - kBoxPad, kScaleCentreEl - kTextHeight * 0.5}, s, kTextHeight, 1.0);
    }

    // --- altitude scale (right) --------------------------------------------------------
    {
        const double ft = sim::to_feet(sim::Length{in.altitude});
        const double top = kScaleCentreEl + kScaleHalfHeight;
        const double bottom = kScaleCentreEl - kScaleHalfHeight;
        const int first =
            static_cast<int>(std::ceil((ft - kScaleHalfHeight / kDegPerFoot) / 100.0)) * 100;
        for (int v = first; v <= ft + kScaleHalfHeight / kDegPerFoot; v += 100) {
            const double el = kScaleCentreEl + (v - ft) * kDegPerFoot;
            if (el < bottom || el > top) {
                continue;
            }
            const bool major = v % 500 == 0;
            line(L, kAltLineAz, el, kAltLineAz + (major ? 0.35 : 0.2), el);
            if (major && std::abs(el - kScaleCentreEl) > 0.7) {
                // Thousands and hundreds, as "1,5" for 1,500 ft.
                const std::string label = std::format("{},{}", v / 1000, std::abs(v % 1000) / 100);
                text(L, {kAltLineAz + 0.5, el - kTextHeight * 0.5}, label, kTextHeight, 0.0);
            }
        }
        line(L, kAltLineAz, bottom, kAltLineAz, top);
        line(L, kAltLineAz - 0.1, kScaleCentreEl, kAltLineAz - 0.4, kScaleCentreEl + 0.2);
        line(L, kAltLineAz - 0.1, kScaleCentreEl, kAltLineAz - 0.4, kScaleCentreEl - 0.2);
        const std::string s =
            std::format("{},{:03}", r.altitude_ft / 1000, std::abs(r.altitude_ft % 1000));
        const double w = text_width("00,000", kTextHeight) + 2.0 * kBoxPad;
        const double right = kAltLineAz + kValueGap + w;
        box(L, right - w, kScaleCentreEl - kBoxHalfHeight, right, kScaleCentreEl + kBoxHalfHeight);
        text(L, {right - kBoxPad, kScaleCentreEl - kTextHeight * 0.5}, s, kTextHeight, 1.0);
    }

    // --- heading scale (bottom) --------------------------------------------------------
    {
        const double span = kHeadingHalfWidth / kDegPerHeadingDeg;
        const int first = static_cast<int>(std::ceil((hdg - span) / 5.0)) * 5;
        for (int h = first; h <= hdg + span; h += 5) {
            const double az = (h - hdg) * kDegPerHeadingDeg;
            const bool major = ((h % 10) + 10) % 10 == 0;
            line(L, az, kHeadingEl, az, kHeadingEl + (major ? 0.35 : 0.2));
            if (major) {
                const int shown = ((h % 360) + 360) % 360 / 10;
                text(L, {az, kHeadingEl + 0.5}, std::format("{:02}", shown), kTextHeight * 0.85,
                     0.5);
            }
        }
        line(L, 0.0, kHeadingEl - 0.1, -0.2, kHeadingEl - 0.4);
        line(L, 0.0, kHeadingEl - 0.1, 0.2, kHeadingEl - 0.4);
    }

    // --- numbers: g (upper left), Mach and AoA (lower left) --------------------------------
    text(L, {kNumbersAz, 2.0}, std::format("{:.1f}", r.g), kTextHeight, 0.0);
    text(L, {kNumbersAz, -7.1}, std::format("{:.2f}", r.mach), kTextHeight, 0.0);
    text(L, {kNumbersAz, -7.9}, std::format("A {:.1f}", r.alpha), kTextHeight, 0.0);

    // --- seeker lock cue (W10b P4b): upper right, under the SHOOT cue ---
    // A boxed "LOCK" while the rail seeker holds a lock (JetView::
    // seeker_locked, the authority — never signal > threshold). An
    // annunciator, not a target symbol: the HUD carries the lock state,
    // not the head's direction, so there is no target angle to draw at.
    if (in.seeker_locked) {
        const std::string lock{"LOCK"};
        const double w = text_width(lock, kTextHeight) + 2.0 * kBoxPad;
        box(L, kCueRightAz - w, kLockEl - kBoxHalfHeight, kCueRightAz, kLockEl + kBoxHalfHeight);
        text(L, {kCueRightAz - kBoxPad, kLockEl - kTextHeight * 0.5}, lock, kTextHeight, 1.0);
    }

    // --- air-to-air target picture (crude-fight slice, row 21) -------------------------------
    // The FCR's Track (JetView::has_target: the Designation's filtered
    // point): a fixed target box at the target's HUD angle with the slant
    // range in NM below it, and a small reticle basket on the target — a
    // steer-onto cue, no lead-compute sight. The HUD is a front field: a
    // target behind the pilot paints nothing, and the range readout stays 0.
    if (in.has_target) {
        const TargetBearingRange tgt = target_bearing_range(in.ecef, in.attitude, in.target_ecef);
        if (tgt.body.x > 0.0) {
            const Point t = angles(tgt.body);
            r.target_range_nm = static_cast<double>(std::lround(tgt.range_nm * 10.0)) / 10.0;
            constexpr double kBoxHalf = 1.0;   // deg, the target box's half size
            constexpr double kBasketR = 0.45;  // deg, the reticle basket's radius
            box(L, t.az - kBoxHalf, t.el - kBoxHalf, t.az + kBoxHalf, t.el + kBoxHalf);
            circle(L, t, kBasketR, 12);
            // The basket's centre dot: a small cross.
            line(L, t.az - 0.12, t.el, t.az + 0.12, t.el);
            line(L, t.az, t.el - 0.12, t.az, t.el + 0.12);
            // The slant range, NM, under the box.
            text(L, {t.az, t.el - kBoxHalf - 0.25 - kTextHeight},
                 std::format("{:.1f}", r.target_range_nm), kTextHeight, 0.5);
        }
    }

    // --- shoot cue (crude-fight slice, row 21): upper right, above the LOCK cue ---
    // Boxed while the shot is valid (JetView::shoot_cue: the release rule's
    // own gates — master arm, a weapon on the selected station, and the
    // weapon's own lock: the radar's Track or the rail seeker). An
    // annunciator like the LOCK cue: it needs no target
    // angle, so it shows with an IR lock and no radar target too.
    if (in.shoot_cue) {
        const std::string cue{"SHOOT"};
        const double w = text_width(cue, kTextHeight) + 2.0 * kBoxPad;
        box(L, kCueRightAz - w, kShootEl - kBoxHalfHeight, kCueRightAz, kShootEl + kBoxHalfHeight);
        text(L, {kCueRightAz - kBoxPad, kShootEl - kTextHeight * 0.5}, cue, kTextHeight, 1.0);
    }

    // --- steering to the selected steerpoint ----------------------------------------------
    if (in.steering) {
        const mission::Steering& s = *in.steering;
        const double reach = std::clamp(s.roll_deg / kCueFullRoll, -1.0, 1.0) *
                             kCueReach;  // right along the horizon
        const sim::Vec3 right = sim::rotate(in.attitude, {0.0, 1.0, 0.0});
        const sim::Vec3 below = sim::rotate(in.attitude, {0.0, 0.0, 1.0});
        const double bank = std::atan2(sim::dot(right, ned.down), sim::dot(below, ned.down));
        constexpr double kRoom = kCueRadius + kCueTail;
        f.cue = {
            std::clamp(fpm.az + reach * std::cos(bank), -kGlassSide + kRoom, kGlassSide - kRoom),
            std::clamp(fpm.el + reach * std::sin(bank), kGlassBottom + kRoom, kGlassTop - kRoom)};
        steering_cue(L, f.cue, s.off_nose_deg);

        const sim::Vec3 there = sim::rotate(to_body, s.ecef - in.ecef);
        if (there.x > 0.0) {
            diamond(L, angles(there));
        }
        r.time_to_go = time_to_go_text(s.time_s);
        r.distance = std::format("{:03}>{:02}", static_cast<int>(std::min(s.distance_nm, 999.0)),
                                 in.steerpoint);
        text(L, {kCueRightAz, kTimeToGoEl}, r.time_to_go, kTextHeight, 1.0);
        text(L, {kCueRightAz, kDistanceEl}, r.distance, kTextHeight, 1.0);
    }

    // --- gear down: AoA bracket left of the FPM --------------------------------------------
    // Fixed in body elevation: the FPM sits at -alpha, so it is centred in the
    // bracket at 13 deg AoA, at the top at 11 (fast) and the bottom at 15 (slow).
    if (in.gear_down) {
        const double az = fpm.az - 1.6;
        line(L, az, -kBracketTop, az, -kBracketBottom);
        line(L, az, -kBracketTop, az + 0.4, -kBracketTop);
        line(L, az, -kBracketBottom, az + 0.4, -kBracketBottom);
    }
    return f;
}

}  // namespace viper::hud
