// A small stroke font for HUD digits and labels, drawn on a 4 x 6 grid
// (x right, y up). Designed for this project.
#include <viper/hud/hud.hpp>

#include <cctype>
#include <utility>
#include <vector>

namespace viper::hud {

namespace {

using P = std::pair<double, double>;
using Stroke = std::vector<P>;

struct Glyph {
    char c;
    std::vector<Stroke> strokes;
};

// Each stroke is a polyline.
const std::vector<Glyph>& glyphs() {
    static const std::vector<Glyph> kGlyphs = {
        {'0', {{{0, 0}, {4, 0}, {4, 6}, {0, 6}, {0, 0}}}},
        {'1', {{{1, 5}, {2, 6}, {2, 0}}, {{1, 0}, {3, 0}}}},
        {'2', {{{0, 6}, {4, 6}, {4, 3}, {0, 3}, {0, 0}, {4, 0}}}},
        {'3', {{{0, 6}, {4, 6}, {4, 0}, {0, 0}}, {{1, 3}, {4, 3}}}},
        {'4', {{{0, 6}, {0, 3}, {4, 3}}, {{3, 6}, {3, 0}}}},
        {'5', {{{4, 6}, {0, 6}, {0, 3}, {4, 3}, {4, 0}, {0, 0}}}},
        {'6', {{{4, 6}, {0, 6}, {0, 0}, {4, 0}, {4, 3}, {0, 3}}}},
        {'7', {{{0, 6}, {4, 6}, {1, 0}}}},
        {'8', {{{0, 0}, {4, 0}, {4, 6}, {0, 6}, {0, 0}}, {{0, 3}, {4, 3}}}},
        {'9', {{{4, 3}, {0, 3}, {0, 6}, {4, 6}, {4, 0}, {0, 0}}}},
        {'.', {{{1.6, 0}, {2.4, 0}, {2.4, 0.8}, {1.6, 0.8}, {1.6, 0}}}},
        {',', {{{2.2, 0.8}, {2.2, 0}, {1.4, -1.2}}}},
        {'-', {{{0.5, 3}, {3.5, 3}}}},
        {':',
         {{{1.6, 1}, {2.4, 1}, {2.4, 1.8}, {1.6, 1.8}, {1.6, 1}},
          {{1.6, 4}, {2.4, 4}, {2.4, 4.8}, {1.6, 4.8}, {1.6, 4}}}},
        {'/', {{{0, 0}, {4, 6}}}},
        {'>', {{{0.5, 5}, {3.5, 3}, {0.5, 1}}}},
        {'A', {{{0, 0}, {0, 4}, {2, 6}, {4, 4}, {4, 0}}, {{0, 3}, {4, 3}}}},
        {'B',
         {{{0, 0}, {0, 6}, {3, 6}, {4, 5}, {4, 4}, {3, 3}, {0, 3}},
          {{3, 3}, {4, 2}, {4, 1}, {3, 0}, {0, 0}}}},
        {'C', {{{4, 6}, {0, 6}, {0, 0}, {4, 0}}}},
        {'D', {{{0, 0}, {0, 6}, {3, 6}, {4, 5}, {4, 1}, {3, 0}, {0, 0}}}},
        {'E', {{{4, 6}, {0, 6}, {0, 0}, {4, 0}}, {{0, 3}, {3, 3}}}},
        {'F', {{{4, 6}, {0, 6}, {0, 0}}, {{0, 3}, {3, 3}}}},
        {'G', {{{4, 6}, {0, 6}, {0, 0}, {4, 0}, {4, 3}, {2, 3}}}},
        {'H', {{{0, 0}, {0, 6}}, {{4, 0}, {4, 6}}, {{0, 3}, {4, 3}}}},
        {'I', {{{1, 6}, {3, 6}}, {{2, 6}, {2, 0}}, {{1, 0}, {3, 0}}}},
        {'J', {{{4, 6}, {4, 0}, {0, 0}, {0, 2}}}},
        {'K', {{{0, 0}, {0, 6}}, {{4, 6}, {0, 2}}, {{1.5, 3.5}, {4, 0}}}},
        {'L', {{{0, 6}, {0, 0}, {4, 0}}}},
        {'M', {{{0, 0}, {0, 6}, {2, 3}, {4, 6}, {4, 0}}}},
        {'N', {{{0, 0}, {0, 6}, {4, 0}, {4, 6}}}},
        {'O', {{{0, 0}, {4, 0}, {4, 6}, {0, 6}, {0, 0}}}},
        {'P', {{{0, 0}, {0, 6}, {4, 6}, {4, 3}, {0, 3}}}},
        {'Q', {{{0, 0}, {4, 0}, {4, 6}, {0, 6}, {0, 0}}, {{2.5, 1.5}, {4.5, -0.5}}}},
        {'R', {{{0, 0}, {0, 6}, {4, 6}, {4, 3}, {0, 3}}, {{1.5, 3}, {4, 0}}}},
        {'S', {{{4, 6}, {0, 6}, {0, 3}, {4, 3}, {4, 0}, {0, 0}}}},
        {'T', {{{0, 6}, {4, 6}}, {{2, 6}, {2, 0}}}},
        {'U', {{{0, 6}, {0, 0}, {4, 0}, {4, 6}}}},
        {'V', {{{0, 6}, {2, 0}, {4, 6}}}},
        {'W', {{{0, 6}, {1, 0}, {2, 3}, {3, 0}, {4, 6}}}},
        {'X', {{{0, 0}, {4, 6}}, {{0, 6}, {4, 0}}}},
        {'Y', {{{0, 6}, {2, 3}, {4, 6}}, {{2, 3}, {2, 0}}}},
        {'Z', {{{0, 6}, {4, 6}, {0, 0}, {4, 0}}}},
    };
    return kGlyphs;
}

constexpr double kAdvance = 5.5;  // grid units per character

const Glyph* find(char c) {
    const char u = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    for (const Glyph& g : glyphs()) {
        if (g.c == u) {
            return &g;
        }
    }
    return nullptr;
}

}  // namespace

double text_width(const std::string& t, double height) noexcept {
    if (t.empty()) {
        return 0.0;
    }
    const double unit = height / 6.0;
    return (static_cast<double>(t.size()) * kAdvance - (kAdvance - 4.0)) * unit;
}

void text(std::vector<Segment>& out, Point at, const std::string& t, double height, double anchor) {
    const double unit = height / 6.0;
    double x = at.az - anchor * text_width(t, height);
    for (const char c : t) {
        if (const Glyph* g = find(c)) {
            for (const Stroke& s : g->strokes) {
                const P* prev = nullptr;
                for (const P& p : s) {
                    if (prev != nullptr) {
                        out.push_back({{x + prev->first * unit, at.el + prev->second * unit},
                                       {x + p.first * unit, at.el + p.second * unit}});
                    }
                    prev = &p;
                }
            }
        }
        x += kAdvance * unit;
    }
}

}  // namespace viper::hud
