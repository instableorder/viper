// Text in a PNG file (its tEXt chunk), which nothing shows: a screenshot carries the view it was
// taken of.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::asset {

// The chunk goes right behind this much of a file: its signature and header.
inline constexpr std::size_t kPngHeaderBytes = 33;
// `keyword`: 1 to 79 characters.
[[nodiscard]] std::vector<std::uint8_t> png_text_chunk(std::string_view keyword,
                                                       std::string_view text);

// The text under a keyword; nullopt if there is none, or if this is no PNG file.
[[nodiscard]] std::optional<std::string> png_text(std::span<const std::uint8_t> file,
                                                  std::string_view keyword);

}  // namespace viper::asset
