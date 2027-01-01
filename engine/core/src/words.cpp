#include <viper/core/words.hpp>

#include <charconv>
#include <cmath>
#include <cstddef>
#include <system_error>
#include <utility>

namespace viper::core {

bool split_words(std::string_view line, std::vector<Word>& out, std::string& error) {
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
        Word t;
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

std::optional<double> to_number(std::string_view text) {
    double v = 0.0;
    const auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), v);
    if (ec != std::errc{} || ptr != text.data() + text.size() || !std::isfinite(v)) {
        return std::nullopt;
    }
    return v;
}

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

}  // namespace viper::core
