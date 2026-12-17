# engine/audio

Sound output (plan B in the master plan; DR-31: synthesised, no recordings).

* `viper_audio` (no device, unit-tested headless):
  * `dsp.hpp`: seeded noise (white, pink, brown), one-pole smoothing, RBJ
    biquads (low/high/band-pass, peak, shelves), a sine oscillator and a
    decaying "thump". Plain float code with no allocation, for the audio
    thread.
  * `mailbox.hpp`: a lock-free latest-value triple buffer. The sim thread
    writes what a sound needs after each tick; the audio thread reads the
    newest value without ever taking the sim mutex.
  * `mixer.hpp`: sources add into one 48 kHz stereo bus, then master volume,
    a pause fade (~80 ms) and a soft limiter that never passes full scale.
    Peak and limiter meters for the UI.
  * `wav.hpp`: 16-bit PCM WAV files, for offline renders and tests.
* `viper_audio_sdl` (built with the window): the output device through
  SDL3's audio stream callback. SDL runs the device on its own thread, which
  is the audio thread: it renders the mixer in blocks from a preallocated
  buffer. The stream is always 48 kHz float stereo and SDL converts to the
  device. The buffer hint is 256 frames (5.3 ms); `SDL_AUDIO_DEVICE_SAMPLE_FRAMES`
  overrides it. No device (a CI box) leaves the app silent with a warning;
  `SDL_AUDIO_DRIVER=dummy` runs the audio thread without a sound card.

Threads in `viper`: the sim thread submits each tick's input to the sound's
mailbox; the main thread sets volume, pause and tuning (atomics and
mailboxes); SDL's audio thread renders. Nothing on the audio thread locks or
allocates.

The game's sounds live in `game/sound`.
