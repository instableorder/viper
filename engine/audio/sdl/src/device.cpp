#include <viper/audio/device.hpp>
#include <viper/core/log.hpp>

#include <SDL3/SDL.h>
#include <algorithm>
#include <string_view>

namespace viper::audio {

namespace {

bool init_audio(bool& owns) {
    if ((SDL_WasInit(SDL_INIT_AUDIO) & SDL_INIT_AUDIO) != 0) {
        owns = false;
        return true;
    }
    owns = SDL_InitSubSystem(SDL_INIT_AUDIO);
    return owns;
}

std::string lower(std::string_view s) {
    std::string out{s};
    std::ranges::transform(out, out.begin(), [](char c) {
        return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    });
    return out;
}

}  // namespace

std::vector<std::string> Device::playback_devices() {
    bool owns = false;
    std::vector<std::string> names;
    if (!init_audio(owns)) {
        return names;
    }
    int count = 0;
    SDL_AudioDeviceID* ids = SDL_GetAudioPlaybackDevices(&count);
    for (int i = 0; ids != nullptr && i < count; ++i) {
        const char* n = SDL_GetAudioDeviceName(ids[i]);
        names.emplace_back(n != nullptr ? n : "?");
    }
    SDL_free(ids);
    if (owns) {
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
    return names;
}

Device::Device(Mixer& mixer, const Options& options) : mixer_(mixer) {
    // The device buffer: small for latency (a throttle move is heard within
    // a few ms); SDL treats it as a hint. An environment override wins.
    if (SDL_GetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES) == nullptr) {
        const std::string frames = std::to_string(options.buffer_frames);
        SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, frames.c_str());
    }
    if (!init_audio(owns_subsystem_)) {
        VIPER_LOG_WARN("audio", "no audio: {}", SDL_GetError());
        return;
    }

    SDL_AudioDeviceID dev = SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK;
    if (!options.name.empty()) {
        const std::string want = lower(options.name);
        int count = 0;
        SDL_AudioDeviceID* ids = SDL_GetAudioPlaybackDevices(&count);
        bool found = false;
        for (int i = 0; ids != nullptr && i < count; ++i) {
            const char* n = SDL_GetAudioDeviceName(ids[i]);
            if (n != nullptr && lower(n).find(want) != std::string::npos) {
                dev = ids[i];
                found = true;
                break;
            }
        }
        if (!found) {
            VIPER_LOG_WARN("audio", "no playback device matches '{}'; using the default",
                           options.name);
            for (int i = 0; ids != nullptr && i < count; ++i) {
                const char* n = SDL_GetAudioDeviceName(ids[i]);
                VIPER_LOG_INFO("audio", "  playback device: {}", n != nullptr ? n : "?");
            }
        }
        SDL_free(ids);
    }

    const SDL_AudioSpec spec{SDL_AUDIO_F32, kChannels, static_cast<int>(kSampleRate)};
    stream_ = SDL_OpenAudioDeviceStream(dev, &spec, &Device::callback, this);
    if (stream_ == nullptr) {
        VIPER_LOG_WARN("audio", "cannot open the audio device: {}", SDL_GetError());
        return;
    }
    const SDL_AudioDeviceID opened = SDL_GetAudioStreamDevice(stream_);
    const char* n = SDL_GetAudioDeviceName(opened);
    name_ = n != nullptr ? n : "default";
    SDL_AudioSpec dspec{};
    if (SDL_GetAudioDeviceFormat(opened, &dspec, &device_frames_)) {
        device_rate_ = dspec.freq;
    }
    scratch_.resize(Mixer::kMaxBlock * kChannels);
    if (!SDL_ResumeAudioStreamDevice(stream_)) {
        VIPER_LOG_WARN("audio", "cannot start the audio device: {}", SDL_GetError());
    }
    VIPER_LOG_INFO("audio", "sound on '{}' ({} driver): device {} Hz, {} frames ({:.1f} ms)", name_,
                   SDL_GetCurrentAudioDriver() != nullptr ? SDL_GetCurrentAudioDriver() : "?",
                   device_rate_, device_frames_,
                   device_rate_ > 0 ? 1000.0 * device_frames_ / device_rate_ : 0.0);
}

Device::~Device() {
    if (stream_ != nullptr) {
        SDL_DestroyAudioStream(stream_);  // stops the callback and closes the device
    }
    if (owns_subsystem_) {
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
}

// SDL's audio thread. `additional` bytes are needed now; render exactly that
// in blocks from a preallocated buffer (no allocation, no locks).
void Device::callback(void* user, SDL_AudioStream* stream, int additional, int /*total*/) {
    auto* self = static_cast<Device*>(user);
    self->callbacks_.fetch_add(1, std::memory_order_relaxed);
    constexpr int kFrameBytes = static_cast<int>(sizeof(float)) * kChannels;
    int frames = additional / kFrameBytes;
    while (frames > 0) {
        const int n = std::min(frames, static_cast<int>(Mixer::kMaxBlock));
        self->mixer_.render(self->scratch_.data(), static_cast<std::size_t>(n));
        SDL_PutAudioStreamData(stream, self->scratch_.data(), n * kFrameBytes);
        frames -= n;
    }
}

}  // namespace viper::audio
