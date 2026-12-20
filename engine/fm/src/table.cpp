#include <viper/fm/table.hpp>

#include <algorithm>
#include <charconv>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace viper::fm {
namespace {

[[noreturn]] void fail(const std::filesystem::path& where, const std::string& what) {
    throw std::runtime_error(where.generic_string() + ": " + what);
}

// Split one CSV line; double quotes protect commas (the 'basis' column).
std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char ch = line[i];
        if (quoted) {
            if (ch == '"' && i + 1 < line.size() && line[i + 1] == '"') {
                cur += '"';
                ++i;
            } else if (ch == '"') {
                quoted = false;
            } else {
                cur += ch;
            }
        } else if (ch == '"') {
            quoted = true;
        } else if (ch == ',') {
            out.push_back(cur);
            cur.clear();
        } else if (ch != '\r') {
            cur += ch;
        }
    }
    out.push_back(cur);
    return out;
}

std::vector<double> unique_sorted(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
    return v;
}

std::size_t index_of(const std::vector<double>& v, double x) {
    return static_cast<std::size_t>(std::lower_bound(v.begin(), v.end(), x) - v.begin());
}

constexpr std::size_t npos = static_cast<std::size_t>(-1);

// The 'unit' column, or npos for a file without one.
std::size_t unit_column(const Csv& csv) {
    for (std::size_t i = 0; i < csv.columns.size(); ++i) {
        if (csv.columns[i] == "unit") {
            return i;
        }
    }
    return npos;
}

}  // namespace

double parse_number(std::string_view text, const std::filesystem::path& where) {
    while (!text.empty() && text.front() == ' ') {
        text.remove_prefix(1);
    }
    while (!text.empty() && text.back() == ' ') {
        text.remove_suffix(1);
    }
    if (!text.empty() && text.front() == '+') {
        text.remove_prefix(1);
    }
    double v = 0.0;
    const auto [end, ec] = std::from_chars(text.data(), text.data() + text.size(), v);
    if (ec != std::errc{} || end != text.data() + text.size()) {
        fail(where, "not a number: '" + std::string(text) + "'");
    }
    return v;
}

Csv Csv::load(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        fail(path, "cannot open");
    }
    Csv csv;
    csv.path = path;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#' || line == "\r") {
            continue;
        }
        auto cells = split(line);
        if (csv.columns.empty()) {
            csv.columns = std::move(cells);
        } else {
            if (cells.size() != csv.columns.size()) {
                fail(path, "row with wrong column count: " + line);
            }
            csv.rows.push_back(std::move(cells));
        }
    }
    if (csv.columns.empty() || csv.rows.empty()) {
        fail(path, "no data");
    }
    return csv;
}

std::size_t Csv::column(std::string_view name) const {
    for (std::size_t i = 0; i < columns.size(); ++i) {
        if (columns[i] == name) {
            return i;
        }
    }
    fail(path, "no column '" + std::string(name) + "'");
}

double Csv::number(std::size_t row, std::size_t col) const {
    return parse_number(rows.at(row).at(col), path);
}

Bracket bracket(const std::vector<double>& x, double at) noexcept {
    const std::size_t n = x.size();
    if (n < 2 || at <= x.front()) {
        return {0, 0.0};
    }
    if (at >= x.back()) {
        return {n - 2, 1.0};
    }
    std::size_t i = 0;
    while (at > x[i + 1]) {
        ++i;  // short axes (<= 20 points): a scan is cheapest
    }
    return {i, (at - x[i]) / (x[i + 1] - x[i])};
}

double Table1::operator()(double at) const noexcept {
    if (x.size() == 1) {
        return y[0];
    }
    const auto [i, t] = bracket(x, at);
    return y[i] + t * (y[i + 1] - y[i]);
}

double Table1::extrapolate(double at) const noexcept {
    if (x.size() == 1) {
        return y[0];
    }
    std::size_t i = 0;
    if (at >= x.back()) {
        i = x.size() - 2;
    } else if (at > x.front()) {
        i = bracket(x, at).i;
    }
    const double t = (at - x[i]) / (x[i + 1] - x[i]);
    return y[i] + t * (y[i + 1] - y[i]);
}

double Table2::operator()(double at_a, double at_b) const noexcept {
    const auto [i, ta] = bracket(a, at_a);
    const auto [j, tb] = bracket(b, at_b);
    const std::size_t nb = b.size();
    const double v00 = v[i * nb + j];
    const double v01 = v[i * nb + j + 1];
    const double v10 = v[(i + 1) * nb + j];
    const double v11 = v[(i + 1) * nb + j + 1];
    const double v0 = v00 + tb * (v01 - v00);
    const double v1 = v10 + tb * (v11 - v10);
    return v0 + ta * (v1 - v0);
}

Table1 load_table1(const std::filesystem::path& path) {
    const Csv csv = Csv::load(path);
    const std::size_t vc = csv.column("value");
    if (vc != 1) {
        fail(path, "expected one key column before 'value'");
    }
    Table1 t;
    for (std::size_t r = 0; r < csv.rows.size(); ++r) {
        t.x.push_back(csv.number(r, 0));
        t.y.push_back(csv.number(r, vc));
    }
    for (std::size_t i = 1; i < t.x.size(); ++i) {
        if (!(t.x[i] > t.x[i - 1])) {
            fail(path, "break points not ascending");
        }
    }
    return t;
}

Table2 load_table2(const std::filesystem::path& path) {
    const Csv csv = Csv::load(path);
    const std::size_t vc = csv.column("value");
    if (vc != 2) {
        fail(path, "expected two key columns before 'value'");
    }
    std::vector<double> ka, kb;
    for (std::size_t r = 0; r < csv.rows.size(); ++r) {
        ka.push_back(csv.number(r, 0));
        kb.push_back(csv.number(r, 1));
    }
    Table2 t;
    t.a = unique_sorted(ka);
    t.b = unique_sorted(kb);
    if (t.a.size() * t.b.size() != csv.rows.size()) {
        fail(path, "not a full grid");
    }
    t.v.assign(csv.rows.size(), 0.0);
    std::vector<bool> seen(csv.rows.size(), false);
    for (std::size_t r = 0; r < csv.rows.size(); ++r) {
        const std::size_t k = index_of(t.a, ka[r]) * t.b.size() + index_of(t.b, kb[r]);
        if (seen[k]) {
            fail(path, "duplicate grid point");
        }
        seen[k] = true;
        t.v[k] = csv.number(r, vc);
    }
    return t;
}

std::map<std::string, double> load_constants(const std::filesystem::path& path) {
    const Csv csv = Csv::load(path);
    const std::size_t kc = csv.column("key");
    const std::size_t vc = csv.column("value");
    const std::size_t uc = unit_column(csv);
    std::map<std::string, double> out;
    for (std::size_t r = 0; r < csv.rows.size(); ++r) {
        if (uc != npos && csv.rows[r][uc] == "text") {
            continue;
        }
        if (!out.emplace(csv.rows[r][kc], csv.number(r, vc)).second) {
            fail(path, "duplicate key " + csv.rows[r][kc]);
        }
    }
    return out;
}

std::map<std::string, std::string> load_text(const std::filesystem::path& path) {
    const Csv csv = Csv::load(path);
    const std::size_t kc = csv.column("key");
    const std::size_t vc = csv.column("value");
    const std::size_t uc = unit_column(csv);
    std::map<std::string, std::string> out;
    for (const auto& row : csv.rows) {
        if (uc != npos && row[uc] == "text" && !out.emplace(row[kc], row[vc]).second) {
            fail(path, "duplicate key " + row[kc]);
        }
    }
    return out;
}

double constant(const std::map<std::string, double>& c, const std::string& key) {
    const auto it = c.find(key);
    if (it == c.end()) {
        throw std::runtime_error("flight-model constant missing: " + key);
    }
    return it->second;
}

}  // namespace viper::fm
