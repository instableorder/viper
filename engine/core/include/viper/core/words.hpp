// The words of the text files that people edit: bindings and routes.
//
//   steerpoint 36.97 -116.6 alt=14000 name="First pass"  # a comment
#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::core {

struct Word {
    std::string key;    // "" for a plain word
    std::string value;  // the word, or the value of key=value
};

// Split a line into words; `key=value` and `key="quoted value"` become one. False, with a
// message, if a quote does not end.
[[nodiscard]] bool split_words(std::string_view line, std::vector<Word>& out, std::string& error);

// All of the text as a finite number.
[[nodiscard]] std::optional<double> to_number(std::string_view text);

// In quotes if it needs them. Quotes inside of it are dropped: they cannot be escaped.
[[nodiscard]] std::string quoted(std::string_view value);

}  // namespace viper::core
