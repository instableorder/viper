// Write and read 16-bit PCM WAV files: offline renders of the mix (a replay
// rendered to sound, CI checks, tuning comparisons), with no audio device.
#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <vector>

namespace viper::audio {

// Interleaved float samples in [-1, 1] (clipped), written as 16-bit PCM.
bool write_wav(const std::filesystem::path& path, std::span<const float> interleaved, int channels,
               int rate);

struct WavData {
    int channels = 0;
    int rate = 0;
    std::vector<float> samples;  // interleaved
};
// Reads what write_wav writes (16-bit PCM). False on any other format.
bool read_wav(const std::filesystem::path& path, WavData& out);

}  // namespace viper::audio
