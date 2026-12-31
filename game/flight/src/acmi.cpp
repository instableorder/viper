#include <viper/flight/acmi.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/vec.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cctype>
#include <cinttypes>
#include <cmath>
#include <format>
#include <vector>

namespace viper::flight {

namespace wp = viper::weapons;

namespace {

constexpr double kDeg = 57.29577951308232;
constexpr char kId[] = "1001";  // object id of the player's jet (hex)

// world::Signature::side is a byte; the sim has no side enum. The convention
// (the scenario runner's, the drone and munition spawns', the jet's signature
// data) is 0 = blue and 1 = red. Any other byte — or no Signature at all, for
// a pose whose entity the ECS cannot find — is an unknown side, written as a
// neutral so the file never guesses a colour.
constexpr std::uint8_t kSideBlue = 0;
constexpr std::uint8_t kSideRed = 1;
constexpr std::uint8_t kSideUnknown = 2;  // not a side the sim defines

// The ACMI type and name for an entity kind, and the coalition and colour for
// a side. The types are made of Tacview's own tags, which choose the shape it
// draws; the colours follow the player jet's own line. Sites are not in the
// published list yet; they (and any other kind) are written as an unknown
// object.
struct AcmiIdentity {
    const char* type;
    const char* name;
    const char* coalition;
    const char* color;
};

AcmiIdentity acmi_identity(std::uint32_t kind, std::uint8_t side) {
    const char* type = "Object+Unknown";
    const char* name = "Unknown";
    if (kind == world::kind::kJet) {
        type = "Medium+Air+FixedWing";
        name = "F-16C";
    } else if (kind == world::kind::kDrone) {
        type = "Medium+Air+FixedWing";
        name = "Drone";
    } else if (kind == world::kind::kBandit) {
        type = "Medium+Air+FixedWing";
        name = "Bandit";
    } else if (kind == world::kind::kFlare) {
        type = "Misc+Decoy+Flare";
        name = "Flare";
    } else if (kind == world::kind::kChaff) {
        type = "Misc+Decoy+Chaff";
        name = "Chaff";
    } else if (kind >= world::kind::kMunitionBase) {
        type = "Weapon+Missile";  // its name comes from the library
    }
    if (side == kSideBlue) {
        return {type, name, "Allies", "Blue"};
    }
    if (side == kSideRed) {
        return {type, name, "Enemies", "Red"};
    }
    return {type, name, "Neutrals", "Yellow"};
}

// "kestrel" is written KESTREL wherever one reads it.
std::string weapon_name(const wp::WeaponLibrary& library, std::uint32_t kind) {
    std::string name =
        library[static_cast<std::uint16_t>(kind - world::kind::kMunitionBase)].codename;
    for (char& c : name) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return name;
}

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

void AcmiWriter::sample(double seconds) {
    if (file_ == nullptr) {
        return;
    }
    std::fprintf(file_, "#%.2f\n", seconds);
}

void AcmiWriter::frame(double seconds, const JetView& v, double agl_m, const AcmiRadar* radar) {
    if (file_ == nullptr) {
        return;
    }
    sample(seconds);
    const fm::FlightData& d = v.data;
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

void AcmiWriter::object(const AcmiObject& o, double undulation,
                        std::span<const AcmiProperty> extra) {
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
    // The per-sample properties (the munitions' speed, Mach, g, seeker state
    // and target id), after the object's type and name; empty for a plain
    // object, which keeps the line this function has always written.
    for (const AcmiProperty& p : extra) {
        std::fprintf(file_, ",%.*s=%s", static_cast<int>(p.key.size()), p.key.data(),
                     p.value.c_str());
    }
    std::fputc('\n', file_);
}

void AcmiWriter::remove(std::uint64_t id) {
    if (file_ == nullptr || seen_.erase(id) == 0) {
        return;
    }
    std::fprintf(file_, "-%" PRIx64 "\n", object_id(id));
}

void AcmiWriter::remove_all_but(const std::set<std::uint64_t>& ids) {
    const std::set<std::uint64_t> before = seen_;
    for (const std::uint64_t id : before) {
        if (!ids.contains(id)) {
            remove(id);
        }
    }
}

void acmi_entities(AcmiWriter& writer, const sim::World& world, const world::Environment& env,
                   const wp::WeaponLibrary& library, std::span<const sim::EntityPose> poses,
                   double undulation) {
    std::set<std::uint64_t> written;
    std::vector<AcmiProperty> props;
    for (const sim::EntityPose& pose : poses) {
        // The entity behind this pose, for its side and (a munition's) g and
        // seeker. A pose whose entity is gone (a stale list) still gets its
        // object; its side is then unknown and written neutral, and a
        // munition's g and seeker properties are absent rather than guessed.
        const sim::Entity e = world.ecs().find(sim::SimId{pose.id});
        const bool burst = !e.is_null() && world.ecs().has<wp::MunitionBody>(e) &&
                           world.ecs().get<wp::MunitionBody>(e).phase == wp::phase::kDead;
        if (burst) {
            continue;
        }
        written.insert(pose.id);
        std::uint8_t side = kSideUnknown;
        if (!e.is_null() && world.ecs().has<world::Signature>(e)) {
            side = world.ecs().get<world::Signature>(e).side;
        }
        AcmiIdentity id = acmi_identity(pose.kind, side);
        std::string weapon;
        props.clear();
        if (pose.kind >= world::kind::kMunitionBase) {
            weapon = weapon_name(library, pose.kind);
            id.name = weapon.c_str();
            // Speed and Mach from the pose's velocity and the atmosphere's
            // sound speed at the round's position. (The sim's own air-data
            // speed and Mach — MunitionBody::s.speed and .s.mach, through the
            // air mass — are the refinement if a wind-corrected Mach is ever
            // wanted; the ground speed over the ISA sound speed is what the
            // published list carries.)
            const double speed = sim::norm(pose.velocity);
            const double mach = speed / env.air(pose.ecef).sound_speed;
            props.push_back({"Speed", std::format("{:.2f}", speed)});
            props.push_back({"Mach", std::format("{:.3f}", mach)});
            if (!e.is_null() && world.ecs().has<wp::MunitionBody>(e)) {
                // The lift limit at the last step, already in g.
                const double g = world.ecs().get<wp::MunitionBody>(e).s.g_available;
                props.push_back({"G", std::format("{:.2f}", g)});
            }
            if (!e.is_null() && world.ecs().has<wp::MunitionSeeker>(e)) {
                const wp::MunitionSeeker& sk = world.ecs().get<wp::MunitionSeeker>(e);
                // The seeker's state byte (0 Off, 1 Search, 2 Track, 3 Memory),
                // verbatim; and the target it is tracking now, as the ACMI
                // object id (the encoding the object lines and LockedTarget
                // use). An unguided round has no MunitionSeeker at all, so
                // neither property is written.
                props.push_back(
                    {"SeekerState", std::format("{}", static_cast<unsigned>(sk.state))});
                if (sk.target.valid()) {
                    props.push_back(
                        {"TargetId", std::format("{:x}", AcmiWriter::object_id(sk.target.value))});
                }
            }
        }
        const AcmiObject o{pose.id, pose.ecef,    pose.attitude, id.type,
                           id.name, id.coalition, id.color};
        writer.object(o, undulation, props);
    }
    writer.remove_all_but(written);
}

}  // namespace viper::flight
