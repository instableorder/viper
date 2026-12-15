#include <viper/input/bindings.hpp>
#include <viper/input/device.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <optional>

namespace viper::input {

namespace {

// --- tokenizer ------------------------------------------------------------------

struct Token {
    std::string key;    // "" for a plain word
    std::string value;  // the word, or the value of key=value
};

// Split a line into words; `key=value` and `key="quoted value"` become one token.
bool tokenize(std::string_view line, std::vector<Token>& out, std::string& error) {
    out.clear();
    std::size_t i = 0;
    const auto space = [](char c) { return c == ' ' || c == '\t'; };
    while (i < line.size()) {
        while (i < line.size() && space(line[i])) {
            ++i;
        }
        if (i >= line.size() || line[i] == '#') {
            break;
        }
        Token t;
        std::string word;
        bool in_value = false;
        while (i < line.size() && !space(line[i])) {
            const char c = line[i];
            if (c == '=' && !in_value) {
                t.key = word;
                word.clear();
                in_value = true;
                ++i;
                continue;
            }
            if (c == '"') {
                const std::size_t end = line.find('"', i + 1);
                if (end == std::string_view::npos) {
                    error = "unterminated quote";
                    return false;
                }
                word += line.substr(i + 1, end - i - 1);
                i = end + 1;
                continue;
            }
            word += c;
            ++i;
        }
        t.value = std::move(word);
        out.push_back(std::move(t));
    }
    return true;
}

std::optional<double> to_double(std::string_view s) {
    double v = 0.0;
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
    if (ec != std::errc{} || ptr != s.data() + s.size() || !std::isfinite(v)) {
        return std::nullopt;
    }
    return v;
}

template <typename T>
std::optional<T> to_int(std::string_view s) {
    int base = 10;
    if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s.remove_prefix(2);
        base = 16;
    }
    T v{};
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), v, base);
    if (ec != std::errc{} || ptr != s.data() + s.size()) {
        return std::nullopt;
    }
    return v;
}

std::optional<std::uint8_t> hat_dir_from(std::string_view s) {
    if (s == "up") {
        return hat::kUp;
    }
    if (s == "right") {
        return hat::kRight;
    }
    if (s == "down") {
        return hat::kDown;
    }
    if (s == "left") {
        return hat::kLeft;
    }
    return std::nullopt;
}

std::string_view hat_dir_name(std::uint8_t d) {
    switch (d) {
        case hat::kUp: return "up";
        case hat::kRight: return "right";
        case hat::kDown: return "down";
        case hat::kLeft: return "left";
        default: return "?";
    }
}

bool parse_map(std::string_view s, std::vector<std::pair<double, double>>& out) {
    out.clear();
    while (!s.empty()) {
        const std::size_t comma = s.find(',');
        const std::string_view pair = s.substr(0, comma);
        const std::size_t colon = pair.find(':');
        if (colon == std::string_view::npos) {
            return false;
        }
        const auto x = to_double(pair.substr(0, colon));
        const auto y = to_double(pair.substr(colon + 1));
        if (!x || !y || *x < 0.0 || *x > 1.0 || *y < 0.0 || *y > 1.0) {
            return false;
        }
        if (!out.empty() && *x <= out.back().first) {
            return false;  // x must increase
        }
        out.emplace_back(*x, *y);
        s = comma == std::string_view::npos ? std::string_view{} : s.substr(comma + 1);
    }
    return out.size() >= 2;
}

// Quote a value if it needs it (spaces, '#', '=', or empty).
std::string quoted(std::string_view v) {
    const bool needs = v.empty() || v.find_first_of(" \t#=\"") != std::string_view::npos;
    if (!needs) {
        return std::string{v};
    }
    std::string out = "\"";
    for (const char c : v) {
        if (c != '"') {  // quotes cannot be escaped; drop them
            out += c;
        }
    }
    out += '"';
    return out;
}

bool valid_alias(std::string_view a) {
    return !a.empty() && std::all_of(a.begin(), a.end(), [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
               c == '_' || c == '-';
    });
}

}  // namespace

// --- Bindings -----------------------------------------------------------------------

const DeviceRef* Bindings::device(std::string_view alias) const {
    for (const DeviceRef& d : devices) {
        if (d.alias == alias) {
            return &d;
        }
    }
    return nullptr;
}

void Bindings::unbind_axis(std::string_view control, bool keep_keyboard) {
    std::erase_if(axes, [&](const AxisBinding& b) { return b.control == control; });
    if (!keep_keyboard) {
        std::erase_if(key_axes, [&](const KeyAxisBinding& b) { return b.control == control; });
    }
}

void Bindings::unbind_action(std::string_view action, bool keep_keyboard) {
    std::erase_if(buttons, [&](const ButtonBinding& b) {
        return b.action == action && !(keep_keyboard && b.source.kind == SourceKind::Key);
    });
}

std::string Bindings::add_device(DeviceRef ref) {
    for (const DeviceRef& d : devices) {
        if (d.vendor == ref.vendor && d.product == ref.product && d.serial == ref.serial &&
            d.instance == ref.instance && (d.vendor != 0 || d.product != 0 || d.name == ref.name)) {
            return d.alias;
        }
    }
    // Alias from the name: lower case letters and digits, made unique.
    std::string base;
    for (const char c : ref.name) {
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) {
            base += c;
        } else if (c >= 'A' && c <= 'Z') {
            base += static_cast<char>(c - 'A' + 'a');
        } else if (!base.empty() && base.back() != '-') {
            base += '-';
        }
        if (base.size() >= 24) {
            break;
        }
    }
    while (!base.empty() && base.back() == '-') {
        base.pop_back();
    }
    if (base.empty()) {
        base = "device";
    }
    std::string alias = base;
    for (int n = 2; device(alias) != nullptr || alias == kKeyboardAlias; ++n) {
        alias = std::format("{}-{}", base, n);
    }
    ref.alias = alias;
    devices.push_back(std::move(ref));
    return alias;
}

// --- parsing ------------------------------------------------------------------------

bool parse_bindings(std::string_view text, Bindings& out, std::vector<ParseError>& errors) {
    out = {};
    const std::size_t errors_before = errors.size();
    std::vector<Token> tokens;
    int line_no = 0;
    while (!text.empty()) {
        ++line_no;
        const std::size_t nl = text.find('\n');
        std::string_view line = text.substr(0, nl);
        text = nl == std::string_view::npos ? std::string_view{} : text.substr(nl + 1);
        if (!line.empty() && line.back() == '\r') {
            line.remove_suffix(1);
        }
        std::string error;
        const auto fail = [&](std::string msg) { errors.push_back({line_no, std::move(msg)}); };
        if (!tokenize(line, tokens, error)) {
            fail(error);
            continue;
        }
        if (tokens.empty()) {
            continue;
        }
        if (!tokens[0].key.empty() || tokens.size() < 2 || !tokens[1].key.empty()) {
            fail("expected '<kind> <name> ...'");
            continue;
        }
        const std::string& kind = tokens[0].value;
        const std::string& name = tokens[1].value;

        if (kind == "device") {
            DeviceRef d;
            d.alias = name;
            if (!valid_alias(name) || name == kKeyboardAlias) {
                fail(std::format("bad device alias '{}'", name));
                continue;
            }
            bool ok = true;
            for (std::size_t i = 2; i < tokens.size() && ok; ++i) {
                const Token& t = tokens[i];
                if (t.key == "vid" || t.key == "pid") {
                    const auto v = to_int<std::uint16_t>(t.value);
                    ok = v.has_value();
                    (t.key == "vid" ? d.vendor : d.product) = v.value_or(0);
                } else if (t.key == "serial") {
                    d.serial = t.value;
                } else if (t.key == "instance") {
                    const auto v = to_int<int>(t.value);
                    ok = v.has_value() && *v >= 0;
                    d.instance = v.value_or(0);
                } else if (t.key == "name") {
                    d.name = t.value;
                } else {
                    ok = false;
                }
                if (!ok) {
                    fail(std::format("bad device field '{}'", t.key.empty() ? t.value : t.key));
                }
            }
            if (!ok) {
                continue;
            }
            if (out.device(name) != nullptr) {
                fail(std::format("device '{}' defined twice", name));
                continue;
            }
            out.devices.push_back(std::move(d));
        } else if (kind == "axis") {
            if (tokens.size() < 4 || !tokens[2].key.empty()) {
                fail("expected 'axis <control> <device> axis=N ...'");
                continue;
            }
            AxisBinding b;
            b.control = name;
            b.device = tokens[2].value;
            bool have_axis = false;
            bool ok = true;
            for (std::size_t i = 3; i < tokens.size() && ok; ++i) {
                const Token& t = tokens[i];
                if (t.key == "axis") {
                    const auto v = to_int<int>(t.value);
                    ok = v.has_value() && *v >= 0;
                    b.axis = v.value_or(0);
                    have_axis = ok;
                } else if (t.key.empty() && t.value == "invert") {
                    b.shape.invert = true;
                } else if (t.key == "deadzone" || t.key == "saturation" || t.key == "curve") {
                    const auto v = to_double(t.value);
                    ok = v.has_value() && *v >= 0.0 && *v <= 1.0;
                    if (ok) {
                        (t.key == "deadzone"     ? b.shape.deadzone
                         : t.key == "saturation" ? b.shape.saturation
                                                 : b.shape.curve) = *v;
                    }
                } else if (t.key == "map") {
                    ok = parse_map(t.value, b.shape.map);
                } else {
                    ok = false;
                }
                if (!ok) {
                    fail(std::format("bad axis field '{}'", t.key.empty() ? t.value : t.key));
                }
            }
            if (ok && !have_axis) {
                fail("axis binding needs axis=N");
                ok = false;
            }
            if (ok && b.shape.saturation <= b.shape.deadzone) {
                fail("saturation must be larger than deadzone");
                ok = false;
            }
            if (ok) {
                out.axes.push_back(std::move(b));
            }
        } else if (kind == "keyaxis") {
            KeyAxisBinding b;
            b.control = name;
            bool ok =
                tokens.size() >= 3 && tokens[2].key.empty() && tokens[2].value == kKeyboardAlias;
            if (!ok) {
                fail("expected 'keyaxis <control> keyboard minus=KEY plus=KEY ...'");
                continue;
            }
            for (std::size_t i = 3; i < tokens.size() && ok; ++i) {
                const Token& t = tokens[i];
                if (t.key == "minus") {
                    b.minus = t.value;
                } else if (t.key == "plus") {
                    b.plus = t.value;
                } else if (t.key == "rate" || t.key == "return") {
                    const auto v = to_double(t.value);
                    ok = v.has_value() && *v >= 0.0 && *v <= 100.0;
                    (t.key == "rate" ? b.rate : b.return_rate) = v.value_or(0.0);
                } else if (t.key.empty() && t.value == "hold") {
                    b.hold = true;
                } else {
                    ok = false;
                }
                if (!ok) {
                    fail(std::format("bad keyaxis field '{}'", t.key.empty() ? t.value : t.key));
                }
            }
            if (ok && b.minus.empty() && b.plus.empty()) {
                fail("keyaxis needs minus=KEY or plus=KEY");
                ok = false;
            }
            if (ok) {
                out.key_axes.push_back(std::move(b));
            }
        } else if (kind == "button") {
            if (tokens.size() != 4 || !tokens[2].key.empty()) {
                fail("expected 'button <action> <device> button=N|hat=N:dir|key=KEY'");
                continue;
            }
            ButtonBinding b;
            b.action = name;
            b.source.device = tokens[2].value;
            const Token& t = tokens[3];
            bool ok = true;
            if (t.key == "button") {
                const auto v = to_int<int>(t.value);
                ok = v.has_value() && *v >= 0;
                b.source.kind = SourceKind::Button;
                b.source.index = v.value_or(0);
            } else if (t.key == "hat") {
                const std::size_t colon = t.value.find(':');
                const auto v = to_int<int>(std::string_view{t.value}.substr(0, colon));
                const auto d = colon == std::string::npos
                                   ? std::nullopt
                                   : hat_dir_from(std::string_view{t.value}.substr(colon + 1));
                ok = v.has_value() && *v >= 0 && d.has_value();
                b.source.kind = SourceKind::Hat;
                b.source.index = v.value_or(0);
                b.source.hat_dir = d.value_or(0);
            } else if (t.key == "key") {
                ok = !t.value.empty() && b.source.device == kKeyboardAlias;
                b.source.kind = SourceKind::Key;
                b.source.key = t.value;
            } else {
                ok = false;
            }
            if (!ok) {
                fail(std::format("bad button source '{}={}'", t.key, t.value));
                continue;
            }
            out.buttons.push_back(std::move(b));
        } else {
            fail(std::format("unknown line kind '{}'", kind));
        }
    }

    // Bindings must name a defined device.
    const auto known = [&](const std::string& alias) {
        return alias == kKeyboardAlias || out.device(alias) != nullptr;
    };
    for (const AxisBinding& b : out.axes) {
        if (!known(b.device) || b.device == kKeyboardAlias) {
            errors.push_back({0, std::format("axis {}: unknown device '{}'", b.control, b.device)});
        }
    }
    std::erase_if(out.axes, [&](const AxisBinding& b) {
        return !known(b.device) || b.device == kKeyboardAlias;
    });
    for (const ButtonBinding& b : out.buttons) {
        if (!known(b.source.device)) {
            errors.push_back(
                {0, std::format("button {}: unknown device '{}'", b.action, b.source.device)});
        }
    }
    std::erase_if(out.buttons, [&](const ButtonBinding& b) { return !known(b.source.device); });
    return errors.size() == errors_before;
}

// --- formatting ---------------------------------------------------------------------

std::string format_bindings(const Bindings& b) {
    std::string s =
        "# Viper bindings, format 1 (see engine/input/include/viper/input/bindings.hpp)\n";
    if (!b.devices.empty()) {
        s += "\n";
    }
    for (const DeviceRef& d : b.devices) {
        s += std::format("device {} vid=0x{:04x} pid=0x{:04x}", d.alias, d.vendor, d.product);
        if (!d.serial.empty()) {
            s += std::format(" serial={}", quoted(d.serial));
        } else {
            s += std::format(" instance={}", d.instance);
        }
        if (!d.name.empty()) {
            s += std::format(" name={}", quoted(d.name));
        }
        s += '\n';
    }
    if (!b.axes.empty() || !b.key_axes.empty()) {
        s += "\n";
    }
    for (const AxisBinding& a : b.axes) {
        s += std::format("axis {} {} axis={}", a.control, a.device, a.axis);
        if (a.shape.invert) {
            s += " invert";
        }
        if (a.shape.deadzone != 0.0) {
            s += std::format(" deadzone={}", a.shape.deadzone);
        }
        if (a.shape.saturation != 1.0) {
            s += std::format(" saturation={}", a.shape.saturation);
        }
        if (a.shape.curve != 0.0) {
            s += std::format(" curve={}", a.shape.curve);
        }
        if (!a.shape.map.empty()) {
            s += " map=";
            for (std::size_t i = 0; i < a.shape.map.size(); ++i) {
                s += std::format("{}{}:{}", i == 0 ? "" : ",", a.shape.map[i].first,
                                 a.shape.map[i].second);
            }
        }
        s += '\n';
    }
    for (const KeyAxisBinding& k : b.key_axes) {
        s += std::format("keyaxis {} keyboard", k.control);
        if (!k.minus.empty()) {
            s += std::format(" minus={}", quoted(k.minus));
        }
        if (!k.plus.empty()) {
            s += std::format(" plus={}", quoted(k.plus));
        }
        s += std::format(" rate={}", k.rate);
        if (k.hold) {
            s += " hold";
        } else {
            s += std::format(" return={}", k.return_rate);
        }
        s += '\n';
    }
    if (!b.buttons.empty()) {
        s += "\n";
    }
    for (const ButtonBinding& bb : b.buttons) {
        s += std::format("button {} {} ", bb.action, bb.source.device);
        switch (bb.source.kind) {
            case SourceKind::Button: s += std::format("button={}", bb.source.index); break;
            case SourceKind::Hat:
                s += std::format("hat={}:{}", bb.source.index, hat_dir_name(bb.source.hat_dir));
                break;
            case SourceKind::Key: s += std::format("key={}", quoted(bb.source.key)); break;
        }
        s += '\n';
    }
    return s;
}

// --- shaping ------------------------------------------------------------------------

double shape_axis(double raw, const AxisShape& shape, bool unipolar) noexcept {
    double x = std::clamp(raw, -1.0, 1.0);
    if (shape.invert) {
        x = -x;
    }
    double sign = 1.0;
    double mag = 0.0;
    if (unipolar) {
        mag = 0.5 * (x + 1.0);
    } else {
        sign = x < 0.0 ? -1.0 : 1.0;
        mag = x < 0.0 ? -x : x;
    }
    // Deadzone and saturation: [deadzone, saturation] -> [0, 1].
    const double span = shape.saturation - shape.deadzone;
    mag = span > 0.0 ? std::clamp((mag - shape.deadzone) / span, 0.0, 1.0) : 0.0;
    if (shape.curve != 0.0) {
        mag = (1.0 - shape.curve) * mag + shape.curve * mag * mag * mag;
    }
    if (shape.map.size() >= 2) {
        const auto& m = shape.map;
        if (mag <= m.front().first) {
            mag = m.front().second;
        } else if (mag >= m.back().first) {
            mag = m.back().second;
        } else {
            for (std::size_t i = 1; i < m.size(); ++i) {
                if (mag <= m[i].first) {
                    const double t = (mag - m[i - 1].first) / (m[i].first - m[i - 1].first);
                    mag = m[i - 1].second + t * (m[i].second - m[i - 1].second);
                    break;
                }
            }
        }
    }
    return sign * mag;
}

}  // namespace viper::input
