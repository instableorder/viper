// Flight-model data tables loaded from data/fm/ (CSV with provenance columns).
//
// Every CSV has a '#' comment header, a column-name row and one row per
// value. Key columns come before the 'value' column; provenance columns
// (printed, page, status, basis) follow it and are ignored here, CI checks
// them (tools/ci/check_fm_provenance.py). Numbers are parsed with
// std::from_chars, so the result does not depend on the C locale.
//
// Lookups interpolate linearly and clamp at the ends of each axis, as the
// TP-1538 simulation did. Only +, -, * and / are used (DR-02).
#pragma once

#include <filesystem>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace viper::fm {

// A parsed CSV file: column names and the text of every cell.
struct Csv {
    std::filesystem::path path;
    std::vector<std::string> columns;
    std::vector<std::vector<std::string>> rows;

    [[nodiscard]] static Csv load(const std::filesystem::path& path);
    [[nodiscard]] std::size_t column(std::string_view name) const;  // throws if missing
    [[nodiscard]] double number(std::size_t row, std::size_t col) const;
};

[[nodiscard]] double parse_number(std::string_view text, const std::filesystem::path& where);

// y(x), linear between break points, clamped outside.
struct Table1 {
    std::vector<double> x;
    std::vector<double> y;

    [[nodiscard]] double operator()(double at) const noexcept;
    // Linear extrapolation outside the break points instead of clamping.
    [[nodiscard]] double extrapolate(double at) const noexcept;
};

// v(a, b) on a full rectangular grid, bilinear, clamped outside.
struct Table2 {
    std::vector<double> a;  // first key (alpha), ascending
    std::vector<double> b;  // second key (beta), ascending
    std::vector<double> v;  // v[i * b.size() + j]

    [[nodiscard]] double operator()(double at_a, double at_b) const noexcept;
};

// Index i and weight t such that the value is (1-t) x[i] + t x[i+1].
struct Bracket {
    std::size_t i;
    double t;
};
[[nodiscard]] Bracket bracket(const std::vector<double>& x, double at) noexcept;

// File loaders. The key columns are the columns before 'value'.
[[nodiscard]] Table1 load_table1(const std::filesystem::path& path);
[[nodiscard]] Table2 load_table2(const std::filesystem::path& path);
// key,value files (mass, gear, engine constants): key -> value.
[[nodiscard]] std::map<std::string, double> load_constants(const std::filesystem::path& path);
[[nodiscard]] double constant(const std::map<std::string, double>& c, const std::string& key);

}  // namespace viper::fm
