// M6 input: bindings file, axis shaping, the mapper (device identity,
// hot-plug, source take-over), the command emitter, and the flight world
// driven by a simulated HOTAS, recorded and replayed with no devices.
#include "test_harness.hpp"

#include <viper/flight/flight.hpp>
#include <viper/fm/f16.hpp>
#include <viper/input/bindings.hpp>
#include <viper/input/mapper.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace viper;
namespace flight = viper::flight;
namespace session = viper::session;

namespace {

bool near(double a, double b, double tol = 1e-12) {
    return std::abs(a - b) <= tol;
}

std::filesystem::path data_dir() {
    return VIPER_DATA_DIR;
}

int fake_key(std::string_view name) {
    static const std::map<std::string, int, std::less<>> keys{
        {"Up", 82}, {"Down", 81}, {"G", 10}, {"PageUp", 75}, {"PageDown", 78}};
    const auto it = keys.find(name);
    return it == keys.end() ? -1 : it->second;
}

// A fake HOTAS: a stick (2 axes, 20 buttons, 1 hat) and a throttle (3 axes).
struct FakeHotas {
    input::DeviceInfo stick_info{"Fake Stick", 0x4098, 0xbe62, "", "/dev/input/event7", 2, 20, 1};
    input::DeviceInfo throttle_info{"Fake Throttle",     0x4098, 0xbe68, "T123",
                                    "/dev/input/event3", 3,      40,     0};
    input::DeviceState stick{{0.0, 0.0}, std::vector<std::uint8_t>(20, 0), {0}};
    input::DeviceState throttle{{-1.0, 0.0, 0.0}, std::vector<std::uint8_t>(40, 0), {}};
    bool stick_plugged = true;

    [[nodiscard]] std::vector<input::ConnectedDevice> connected() const {
        std::vector<input::ConnectedDevice> out;
        out.push_back({&throttle_info, &throttle});
        if (stick_plugged) {
            out.push_back({&stick_info, &stick});
        }
        return out;
    }
};

constexpr const char* kHotasBindings = R"(
device stick vid=0x4098 pid=0xbe62 instance=0 name="Fake Stick"
device throttle vid=0x4098 pid=0xbe68 serial=T123
axis pitch stick axis=1 deadzone=0.02
axis roll stick axis=0
axis throttle throttle axis=0 map=0:0,0.8:0.77,1:1
keyaxis pitch keyboard minus=Up plus=Down rate=2 return=4
keyaxis throttle keyboard minus=PageDown plus=PageUp rate=0.5 hold
button gear_toggle throttle button=12
button gear_toggle keyboard key=G
button trim_nose_down stick hat=0:up
button wheel_brakes stick button=3
button pause stick button=19
)";

}  // namespace

VIPER_TEST("input: bindings parse, format and round-trip") {
    input::Bindings b;
    std::vector<input::ParseError> errors;
    CHECK(input::parse_bindings(kHotasBindings, b, errors));
    CHECK(errors.empty());
    CHECK(b.devices.size() == 2);
    CHECK(b.devices[0].vendor == 0x4098 && b.devices[0].product == 0xbe62);
    CHECK(b.devices[0].name == "Fake Stick");
    CHECK(b.devices[1].serial == "T123");
    CHECK(b.axes.size() == 3);
    CHECK(b.axes[0].shape.deadzone == 0.02);
    CHECK(b.axes[2].shape.map.size() == 3);
    CHECK(b.key_axes.size() == 2 && b.key_axes[1].hold);
    CHECK(b.buttons.size() == 5);
    CHECK(b.buttons[2].source.kind == input::SourceKind::Hat && b.buttons[2].source.hat_dir == 1);

    input::Bindings again;
    CHECK(input::parse_bindings(input::format_bindings(b), again, errors));
    CHECK(again == b);

    // The flight defaults parse cleanly too.
    input::Bindings defaults;
    CHECK(input::parse_bindings(flight::default_bindings_text(), defaults, errors));
    CHECK(errors.empty());
    CHECK(input::parse_bindings(input::format_bindings(defaults), again, errors) &&
          again == defaults);

    // Bad lines are reported with their line number and skipped.
    errors.clear();
    input::Bindings bad;
    CHECK(!input::parse_bindings(
        "device s vid=1 pid=2\naxis pitch s axis=x\nfrobnicate a b\naxis roll s axis=0\n"
        "button gear_toggle nosuch button=1\n",
        bad, errors));
    CHECK(errors.size() == 3);
    CHECK(errors[0].line == 2 && errors[1].line == 3);
    CHECK(bad.axes.size() == 1 && bad.buttons.empty());
}

VIPER_TEST("input: axis shaping") {
    input::AxisShape s;
    CHECK(input::shape_axis(0.5, s, false) == 0.5);
    CHECK(input::shape_axis(-1.0, s, false) == -1.0);
    CHECK(input::shape_axis(-1.0, s, true) == 0.0);
    CHECK(input::shape_axis(1.0, s, true) == 1.0);
    CHECK(input::shape_axis(0.0, s, true) == 0.5);
    CHECK(input::normalise_axis(-32768) == -1.0 && input::normalise_axis(32767) == 1.0);

    s.invert = true;
    CHECK(input::shape_axis(0.25, s, false) == -0.25);
    s = {};
    s.deadzone = 0.1;
    CHECK(input::shape_axis(0.05, s, false) == 0.0);
    CHECK(input::shape_axis(-0.05, s, false) == 0.0);
    CHECK(near(input::shape_axis(0.55, s, false), 0.5));
    CHECK(input::shape_axis(1.0, s, false) == 1.0);
    s.saturation = 0.9;
    CHECK(input::shape_axis(0.95, s, false) == 1.0);
    s = {};
    s.curve = 1.0;
    CHECK(near(input::shape_axis(-0.5, s, false), -0.125));
    CHECK(input::shape_axis(1.0, s, false) == 1.0);
    // Throttle with the afterburner detent at 80 % of travel = military.
    s = {};
    s.map = {{0.0, 0.0}, {0.8, 0.77}, {1.0, 1.0}};
    CHECK(near(input::shape_axis(0.6, s, true), 0.77));  // raw 0.6 = 80 % of travel
    CHECK(near(input::shape_axis(-1.0, s, true), 0.0));
    CHECK(near(input::shape_axis(1.0, s, true), 1.0));
    CHECK(near(input::shape_axis(0.8, s, true), 0.885));
}

VIPER_TEST("input: mapper, device identity, take-over and hot-plug") {
    const input::ControlSet& cs = flight::control_set();
    input::Bindings b;
    std::vector<input::ParseError> errors;
    CHECK(input::parse_bindings(kHotasBindings, b, errors));
    input::Mapper m{cs};
    CHECK(m.set_bindings(b, fake_key).empty());

    FakeHotas h;
    // A second identical stick on an earlier path would be instance 0: the
    // bound stick must then be found as instance 1. Here there is one.
    auto devs = h.connected();
    m.attach(devs);
    CHECK(m.attached("stick") != nullptr && m.attached("throttle") != nullptr);

    input::KeyboardState kb{};
    input::ControlFrame f;
    constexpr double dt = 1.0 / 400.0;
    h.stick.axes = {0.3, -0.5};
    h.throttle.axes[0] = 0.6;  // 80 % of travel
    m.update(dt, kb, f);
    CHECK(near(f.axes[flight::axis::kRoll], 0.3));
    CHECK(near(f.axes[flight::axis::kPitch], -(0.5 - 0.02) / 0.98));
    CHECK(near(f.axes[flight::axis::kThrottle], 0.77));
    CHECK(m.axis_source(flight::axis::kPitch) == "stick");

    // Keyboard takes pitch over while a key is held; it starts from the
    // current value and returns to centre after release.
    kb.down[81] = 1;  // Down = aft
    m.update(dt, kb, f);
    CHECK(m.axis_source(flight::axis::kPitch) == "keyboard");
    const double start = -(0.5 - 0.02) / 0.98;
    CHECK(near(f.axes[flight::axis::kPitch], start + 2.0 * dt));
    kb.down[81] = 0;
    for (int i = 0; i < 400; ++i) {
        m.update(dt, kb, f);
    }
    CHECK(f.axes[flight::axis::kPitch] == 0.0);
    // Sensor noise does not take the axis back; a real movement does.
    h.stick.axes[1] = -0.51;
    m.update(dt, kb, f);
    CHECK(m.axis_source(flight::axis::kPitch) == "keyboard");
    h.stick.axes[1] = 0.6;
    m.update(dt, kb, f);
    CHECK(m.axis_source(flight::axis::kPitch) == "stick");

    // Buttons and hats: edges once, held while down.
    h.throttle.buttons[12] = 1;
    h.stick.hats[0] = input::hat::kUp;
    m.update(dt, kb, f);
    CHECK(f.edges.size() == 2);
    CHECK(f.held[flight::action::kGearToggle] == 1 && f.held[flight::action::kTrimNoseDown] == 1);
    m.update(dt, kb, f);
    CHECK(f.edges.empty());

    // Unplug the stick: pitch and roll centre, its buttons release, the
    // throttle (another device) is untouched.
    h.stick.buttons[3] = 1;
    m.update(dt, kb, f);
    CHECK(f.held[flight::action::kWheelBrakes] == 1);
    h.stick_plugged = false;
    devs = h.connected();
    m.attach(devs);
    m.update(dt, kb, f);
    CHECK(f.axes[flight::axis::kPitch] == 0.0 && f.axes[flight::axis::kRoll] == 0.0);
    CHECK(f.held[flight::action::kWheelBrakes] == 0 && f.held[flight::action::kTrimNoseDown] == 0);
    CHECK(near(f.axes[flight::axis::kThrottle], 0.77));
    CHECK(m.axis_source(flight::axis::kPitch).empty());

    // Re-plug (new path, as after a USB re-enumeration): bindings come back.
    h.stick_info.path = "/dev/input/event12";
    h.stick_plugged = true;
    devs = h.connected();
    m.attach(devs);
    m.update(dt, kb, f);
    CHECK(near(f.axes[flight::axis::kRoll], 0.3));
    CHECK(m.axis_source(flight::axis::kPitch) == "stick");

    // A throttle that goes away holds its value (on_loss = Hold).
    std::vector<input::ConnectedDevice> only_stick{{&h.stick_info, &h.stick}};
    m.attach(only_stick);
    m.update(dt, kb, f);
    CHECK(near(f.axes[flight::axis::kThrottle], 0.77));

    // Identity: serial must match; identical devices without serial are
    // told apart by path order.
    input::DeviceInfo twin = h.stick_info;
    twin.path = "/dev/input/event1";  // sorts before event12
    std::vector<input::ConnectedDevice> twins{{&h.stick_info, &h.stick}, {&twin, &h.stick}};
    input::DeviceRef ref = *b.device("stick");
    CHECK(input::Mapper::match(ref, twins) == 1U);
    ref.instance = 1;
    CHECK(input::Mapper::match(ref, twins) == 0U);
    ref = *b.device("throttle");
    CHECK(!input::Mapper::match(ref, twins).has_value());
}

VIPER_TEST("input: a key tapped between two reads is seen once, a held one stays down") {
    constexpr std::size_t kKey = 25;
    input::Keyboard keyboard;
    const auto down = [&] { return keyboard.read().down[kKey] != 0; };
    CHECK(!down());
    keyboard.press(kKey);
    keyboard.release(kKey);
    CHECK(down());
    CHECK(!down());

    keyboard.press(kKey);
    CHECK(down() && down());
    keyboard.release(kKey);
    CHECK(!down());

    // Tapped, and pressed again at once: it is held.
    keyboard.press(kKey);
    keyboard.release(kKey);
    keyboard.press(kKey);
    CHECK(down() && down());
}

VIPER_TEST("input: the keyboard goes on from where a new flight has the controls") {
    input::Bindings b;
    std::vector<input::ParseError> errors;
    CHECK(input::parse_bindings(kHotasBindings, b, errors));
    input::Mapper m{flight::control_set()};
    CHECK(m.set_bindings(b, fake_key).empty());
    input::KeyboardState kb{};
    input::ControlFrame f;
    constexpr double dt = 1.0 / 400.0;
    std::array<double, flight::axis::kCount> start{};
    start[flight::axis::kThrottle] = 0.6;

    // Nothing drives the throttle yet, then the keyboard does.
    m.place_axes(start);
    m.update(dt, kb, f);
    CHECK(f.axes[flight::axis::kThrottle] == 0.6);
    kb.down[75] = 1;  // PageUp
    m.update(dt, kb, f);
    CHECK(near(f.axes[flight::axis::kThrottle], 0.6 + 0.5 * dt));
    kb.down[75] = 0;
    m.update(dt, kb, f);
    start[flight::axis::kThrottle] = 0.0;
    m.place_axes(start);
    m.update(dt, kb, f);
    CHECK(f.axes[flight::axis::kThrottle] == 0.0);

    // A throttle on the desk stays where the hand has it.
    FakeHotas h;
    h.throttle.axes[0] = 0.6;
    const auto devices = h.connected();
    m.attach(devices);
    m.update(dt, kb, f);
    h.throttle.axes[0] = 1.0;
    m.update(dt, kb, f);
    CHECK(f.axes[flight::axis::kThrottle] == 1.0);
    m.place_axes(start);
    m.update(dt, kb, f);
    CHECK(f.axes[flight::axis::kThrottle] == 1.0);
}

VIPER_TEST("input: a menu that takes the controls lets go of what is held") {
    const input::ControlSet& cs = flight::control_set();
    const input::CommandEmitter em{cs, flight::command::kAxis, flight::command::kAction};
    input::ControlFrame f;
    f.axes.assign(cs.axes.size(), 0.0);
    f.held.assign(cs.actions.size(), 0);
    std::vector<sim::Command> out;
    em.release_held(f, 7, out);
    CHECK(out.empty());
    f.held[flight::action::kWeaponRelease] = 1;
    f.held[flight::action::kPause] = 1;  // the app's own
    em.release_held(f, 7, out);
    CHECK(out.size() == 1);
    CHECK(out[0].type == flight::command::kAction && out[0].tick == 7);
    CHECK(out[0].target == flight::action::kWeaponRelease && out[0].value == 0.0);
}

VIPER_TEST("input: command emitter sends changes only, quantised") {
    const input::ControlSet& cs = flight::control_set();
    input::CommandEmitter em{cs, flight::command::kAxis, flight::command::kAction};
    input::ControlFrame f;
    f.axes.assign(cs.axes.size(), 0.0);
    f.held.assign(cs.actions.size(), 0);
    std::vector<sim::Command> out;
    em.emit(f, 10, out);
    CHECK(out.size() == cs.axes.size());  // everything once at the start
    out.clear();
    em.emit(f, 11, out);
    CHECK(out.empty());
    f.axes[flight::axis::kRoll] = 0.1 / 4096.0;  // below the quantum: nothing
    em.emit(f, 12, out);
    CHECK(out.empty());
    f.axes[flight::axis::kRoll] = 0.3;
    f.edges = {{flight::action::kGearToggle, true},
               {flight::action::kPause, true},
               {flight::action::kMarkLog, true}};
    em.emit(f, 13, out);
    CHECK(out.size() == 2);  // the roll change and the gear press, not the local ones
    CHECK(out[0].type == flight::command::kAxis && out[0].target == flight::axis::kRoll);
    CHECK(out[0].value == input::CommandEmitter::quantise(0.3) && out[0].tick == 13);
    CHECK(out[1].type == flight::command::kAction && out[1].value == 1.0);
    CHECK(std::abs(out[0].value - 0.3) <= 0.5 / 4096.0);
}

VIPER_TEST("fm: state save and load continues bit for bit") {
    fm::F16 a{data_dir() / "fm"};
    fm::F16 b{data_dir() / "fm"};
    const fm::Atmosphere atm{};
    const fm::FlatTerrain ground{570.0};
    CHECK(a.place_in_air(0.632, -2.008, 3000.0, 0.5, 180.0, atm));
    CHECK(a.state_size() <= fm::F16::kMaxStateSize);
    fm::Controls c;
    c.throttle = a.trim_throttle();
    for (int i = 0; i < 400; ++i) {
        c.roll = i < 200 ? 0.6 : -0.2;
        c.pitch = 0.3;
        a.step(c, ground, atm);
    }
    std::array<double, fm::F16::kMaxStateSize> buf{};
    const std::size_t n = a.save_state(buf);
    CHECK(n == a.state_size() && n > 0);
    CHECK(b.load_state(std::span<const double>{buf.data(), n}));
    CHECK(!b.load_state(std::span<const double>{buf.data(), n - 1}));
    for (int i = 0; i < 800; ++i) {
        c.roll = -0.5;
        c.pitch = i < 400 ? 0.8 : -0.2;
        a.step(c, ground, atm);
        b.step(c, ground, atm);
    }
    std::array<double, fm::F16::kMaxStateSize> sa{}, sb{};
    CHECK(a.save_state(sa) == n && b.save_state(sb) == n);
    CHECK(sa == sb);
}

namespace {

struct FlightWorld {
    std::unique_ptr<sim::World> world = std::make_unique<sim::World>(0xF16);
    std::unique_ptr<session::Session> session =
        std::make_unique<session::Session>(*world, data_dir(), nullptr);
    flight::Flight& flight = session->flight;
};

// A HOTAS pilot: full afterburner, rotate at about 150 kt, gear up, some
// rolling and trimming, all through the mapper and emitter.
void fly_scripted(FlightWorld& fw, sim::Tick ticks, sim::Tick from = 0) {
    input::Bindings b;
    std::vector<input::ParseError> errors;
    (void)input::parse_bindings(kHotasBindings, b, errors);
    input::Mapper m{flight::control_set()};
    (void)m.set_bindings(b, fake_key);
    input::CommandEmitter em{flight::control_set(), flight::command::kAxis,
                             flight::command::kAction};
    FakeHotas h;
    auto devs = h.connected();
    m.attach(devs);
    input::KeyboardState kb{};
    input::ControlFrame f;
    std::vector<sim::Command> cmds;
    for (sim::Tick t = from; t < from + ticks; ++t) {
        const double s = sim::seconds(t);
        h.throttle.axes[0] = s < 1.0 ? -1.0 : 1.0;
        const double cas = fw.flight.view(*fw.world).data.cas;
        h.stick.axes[1] = cas > 77.0 ? 0.5 : 0.0;  // aft stick past ~150 kt
        h.stick.axes[0] = (s > 25.0 && s < 27.0) ? 0.8 : 0.0;
        h.throttle.buttons[12] = (s > 20.0 && s < 20.5) ? 1 : 0;  // gear up
        h.stick.hats[0] = (s > 30.0 && s < 31.0) ? input::hat::kUp : 0;
        m.update(sim::kTickSeconds, kb, f);
        cmds.clear();
        em.emit(f, fw.world->tick(), cmds);
        for (const sim::Command& c : cmds) {
            CHECK(fw.world->submit(c));
        }
        fw.world->step();
    }
}

}  // namespace

VIPER_TEST("flight: a HOTAS flight replays to the same hash with no devices") {
    FlightWorld live;
    live.flight.populate(*live.world);
    sim::Recorder recorder{*live.world, "test", 4000};
    fly_scripted(live, 40ULL * 400);
    const sim::Recording rec = recorder.finish();
    const flight::JetView v = live.flight.view(*live.world);
    std::printf("  HOTAS take-off: %.0f m, %.0f KCAS, gear %.2f, pitch trim %.2f g, %zu commands\n",
                v.data.altitude - 570.0, v.data.cas / 0.514444, v.gear, v.pitch_trim,
                rec.commands.size());
    // It actually flew: airborne, climbing, gear up, trimmed nose down.
    CHECK(v.data.altitude > 570.0 + 150.0);
    CHECK(!v.data.weight_on_wheels);
    CHECK(v.gear < 1.0);
    CHECK(v.pitch_trim < 0.0);
    CHECK(rec.commands.size() > 10);

    // Replay into a fresh world: no mapper, no devices, only the recording.
    FlightWorld fresh;
    const sim::ReplayResult r = sim::replay(*fresh.world, rec);
    CHECK(r.ok);
    CHECK(r.hashes_checked == 40);
    CHECK(r.final_hash == live.world->state_hash());

    // Seek: start from the 20 s keyframe.
    FlightWorld seek;
    const sim::ReplayResult r2 = sim::replay(*seek.world, rec, 25ULL * 400);
    CHECK(r2.ok && r2.start_tick == 20ULL * 400 && r2.final_hash == r.final_hash);

    // A recording that disagrees fails the replay.
    sim::Recording edited = rec;
    for (sim::Command& c : edited.commands) {
        if (c.type == flight::command::kAxis && c.target == flight::axis::kRoll && c.value > 0.0) {
            c.value = 0.2;
            break;
        }
    }
    FlightWorld wrong;
    CHECK(!sim::replay(*wrong.world, edited).ok);
}

VIPER_TEST("flight: snapshot mid-flight resumes bit for bit") {
    FlightWorld a;
    a.flight.populate(*a.world);
    fly_scripted(a, 22ULL * 400);
    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);
    fly_scripted(a, 6ULL * 400, 22ULL * 400);

    FlightWorld b;
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    fly_scripted(b, 6ULL * 400, 22ULL * 400);
    CHECK(a.world->state_hash() == b.world->state_hash());
}

VIPER_TEST("input: WinWing Orion 2 default profile (probe values from a real unit)") {
    input::Bindings b;
    std::vector<input::ParseError> errors;
    CHECK(input::parse_bindings(flight::default_bindings_text(), b, errors));
    input::Mapper m{flight::control_set()};
    (void)m.set_bindings(b, fake_key);  // fake_key knows few key names: warnings expected
    // The probe reported these devices (serials differ per unit; the profile matches by id).
    input::DeviceInfo stick{"Winwing WINCTRL Orion Joystick Base Metal 2 + JGRIP-F16 + MFSSB",
                            0x4098,
                            0xbeaa,
                            "7D38",
                            "/dev/input/event259",
                            6,
                            42,
                            1};
    input::DeviceInfo throttle{"Winwing WINCTRL Orion Throttle Base II + TGRIP-F16",
                               0x4098,
                               0xbe68,
                               "5487",
                               "/dev/input/event19",
                               8,
                               79,
                               0};
    input::DeviceState ss{std::vector<double>(6, 0.0), std::vector<std::uint8_t>(42, 0), {0}};
    input::DeviceState ts{std::vector<double>(8, 0.0), std::vector<std::uint8_t>(79, 0), {}};
    std::vector<input::ConnectedDevice> devs{{&stick, &ss}, {&throttle, &ts}};
    m.attach(devs);
    input::KeyboardState kb{};
    input::ControlFrame f;
    // Stick full forward and right; throttle at the idle detent.
    ss.axes[0] = 0.987;
    ss.axes[1] = -0.975;
    ts.axes[3] = 0.866;
    ts.buttons[41] = 1;  // gear handle down
    m.update(sim::kTickSeconds, kb, f);
    CHECK(f.axes[flight::axis::kRoll] > 0.98 && f.axes[flight::axis::kPitch] < -0.97);
    CHECK(f.axes[flight::axis::kThrottle] == 0.0);
    CHECK(f.held[flight::action::kGearDown] == 1);
    // Full afterburner.
    ts.axes[3] = -0.976;
    m.update(sim::kTickSeconds, kb, f);
    CHECK(f.axes[flight::axis::kThrottle] > 0.97);
    // Gear handle up.
    ts.buttons[41] = 0;
    ts.buttons[40] = 1;
    m.update(sim::kTickSeconds, kb, f);
    CHECK(f.held[flight::action::kGearUp] == 1 && f.held[flight::action::kGearDown] == 0);
}

VIPER_TEST("input: an action with a command of its own sends it at the press") {
    const input::ControlSet& cs = flight::control_set();
    input::CommandEmitter em{cs, flight::command::kAxis, flight::command::kAction};
    const std::size_t next = cs.action_index("steerpoint_next").value_or(0);
    input::ControlFrame frame;
    frame.held.assign(cs.actions.size(), 0);
    frame.held[next] = 1;
    frame.edges = {{next, true}};
    std::vector<sim::Command> out;
    em.emit(frame, 7, out);
    CHECK(out.size() == 1);
    CHECK(out[0].type == world::command::kSteerpoint && out[0].tick == 7);
    CHECK(out[0].target == world::command::steerpoint::kNext && out[0].value == 1.0);
    out.clear();
    em.release_held(frame, 8, out);
    frame.edges = {{next, false}};
    em.emit(frame, 8, out);
    CHECK(out.empty());
}
