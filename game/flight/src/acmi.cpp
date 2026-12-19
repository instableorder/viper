#include <viper/flight/acmi.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cinttypes>
#include <cmath>

namespace viper::flight {

namespace {

constexpr double kDeg = 57.29577951308232;
constexpr char kId[] = "1001";  // object id of the player's jet (hex)

}  // namespace

AcmiWriter::AcmiWriter(const std::filesystem::path& path, const std::string& title,
                       const std::string& reference_time) {
    file_ = std::fopen(path.string().c_str(), "wb");
    if (file_ == nullptr) {
        return;
    }
    std::fputs("\xEF\xBB\xBF", file_);  // UTF-8 byte order mark, as Tacview writes it
    std::fputs("FileType=text/acmi/tacview\nFileVersion=2.2\n", file_);
    std::fprintf(file_, "0,ReferenceTime=%s\n", reference_time.c_str());
    std::fprintf(file_, "0,Title=%s\n", title.c_str());
    std::fputs("0,DataSource=Viper\n0,DataRecorder=Viper\n", file_);
}

AcmiWriter::~AcmiWriter() {
    if (file_ != nullptr) {
        std::fclose(file_);
    }
}

void AcmiWriter::frame(double seconds, const JetView& v, double agl_m, const AcmiRadar* radar) {
    if (file_ == nullptr) {
        return;
    }
    const fm::FlightData& d = v.data;
    std::fprintf(file_, "#%.2f\n", seconds);
    // T = Longitude | Latitude | Altitude (m above mean sea level) | Roll |
    // Pitch | Yaw (true heading), degrees.
    std::fprintf(file_, "%s,T=%.7f|%.7f|%.2f|%.2f|%.2f|%.2f", kId, d.longitude * kDeg,
                 d.latitude * kDeg, d.altitude, d.roll * kDeg, d.pitch * kDeg,
                 std::fmod(d.heading * kDeg + 360.0, 360.0));
    if (first_) {
        std::fputs(
            ",Type=Medium+Air+FixedWing,Name=F-16C-50,Pilot=Viper,Coalition=Allies,Color=Blue",
            file_);
        first_ = false;
    }
    std::fprintf(file_, ",CAS=%.2f,TAS=%.2f,Mach=%.3f,AOA=%.2f,AOS=%.2f", d.cas, d.tas, d.mach,
                 d.alpha_deg, d.beta_deg);
    if (agl_m >= 0.0) {
        std::fprintf(file_, ",AGL=%.2f", agl_m);
    }
    // Tacview's throttle: 1 at military power, above 1 in afterburner.
    const double thr = v.axes[axis::kThrottle];
    const double tacview_thr = thr <= 0.77 ? thr / 0.77 : 1.0 + (thr - 0.77) / 0.23;
    std::fprintf(file_,
                 ",VerticalGForce=%.2f,LateralGForce=%.2f,Throttle=%.3f,LandingGear=%.2f,"
                 "AirBrakes=%d,FuelWeight=%.0f",
                 d.nz, d.ny, tacview_thr, v.gear, v.speed_brake ? 1 : 0, d.fuel);
    if (radar != nullptr) {
        std::fprintf(file_, ",RadarMode=%d", radar->mode);
        if (radar->mode != 0) {
            std::fprintf(file_,
                         ",RadarAzimuth=%.2f,RadarElevation=%.2f,RadarRange=%.0f,"
                         "RadarHorizontalBeamwidth=%.2f,RadarVerticalBeamwidth=%.2f",
                         radar->azimuth, radar->elevation, radar->range,
                         radar->horizontal_beamwidth, radar->vertical_beamwidth);
        }
        std::fprintf(file_, ",LockedTargetMode=%d", radar->locked ? 1 : 0);
        if (radar->locked) {
            std::fprintf(file_,
                         ",LockedTargetAzimuth=%.2f,LockedTargetElevation=%.2f,"
                         "LockedTargetRange=%.0f",
                         radar->locked_azimuth, radar->locked_elevation, radar->locked_range);
            if (radar->locked_object != 0) {
                std::fprintf(file_, ",LockedTarget=%" PRIx64, object_id(radar->locked_object));
            }
        }
    }
    std::fputc('\n', file_);
}

void AcmiWriter::object(const AcmiObject& o, double undulation) {
    if (file_ == nullptr) {
        return;
    }
    const sim::geo::Geodetic g = sim::geo::to_geodetic(o.ecef);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Vec3 x = sim::rotate(o.attitude, {1.0, 0.0, 0.0});
    const sim::Vec3 y = sim::rotate(o.attitude, {0.0, 1.0, 0.0});
    const sim::Vec3 z = sim::rotate(o.attitude, {0.0, 0.0, 1.0});
    const double heading = std::atan2(sim::dot(x, n.east), sim::dot(x, n.north)) * kDeg;
    const double pitch = std::asin(std::clamp(-sim::dot(x, n.down), -1.0, 1.0)) * kDeg;
    const double roll = std::atan2(sim::dot(y, n.down), sim::dot(z, n.down)) * kDeg;
    std::fprintf(file_, "%" PRIx64 ",T=%.7f|%.7f|%.2f|%.2f|%.2f|%.2f", object_id(o.id),
                 g.longitude.si() * kDeg, g.latitude.si() * kDeg, g.height.si() - undulation, roll,
                 pitch, std::fmod(heading + 360.0, 360.0));
    if (seen_.insert(o.id).second) {
        std::fprintf(file_, ",Type=%s,Name=%s,Coalition=%s,Color=%s", o.type, o.name, o.coalition,
                     o.color);
    }
    std::fputc('\n', file_);
}

void AcmiWriter::remove(std::uint64_t id) {
    if (file_ == nullptr || seen_.erase(id) == 0) {
        return;
    }
    std::fprintf(file_, "-%" PRIx64 "\n", object_id(id));
}

}  // namespace viper::flight
