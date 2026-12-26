// TEMPORARY: numbers to try without a build, VIPER_DEV="stir=0.2,lapse=5".
#pragma once
#include <cstdlib>
#include <string>
namespace viper::render {
inline float dial(const char* name, float normal) {
    const char* all = std::getenv("VIPER_DEV");
    if (all == nullptr) {
        return normal;
    }
    const std::string text = "," + std::string(all);
    const std::size_t at = text.find("," + std::string(name) + "=");
    return at == std::string::npos ? normal : std::strtof(text.c_str() + at + std::string(name).size() + 2, nullptr);
}
}  // namespace viper::render
