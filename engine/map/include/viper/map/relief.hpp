// The ground of a baked theatre in tiles: its relief, alone or over photographs.
#pragma once

#include <viper/map/projection.hpp>
#include <viper/terrain/surface.hpp>
#include <viper/terrain/theatre.hpp>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace viper::map {

enum class Look : std::uint8_t {
    Night,   // relief alone, in the colours of the night
    Photos,  // aerial photographs, shaded by the relief, with water and forests made clear
};

struct Picture {
    Tile tile;
    std::vector<std::uint8_t> rgba;  // Tile::kPixels squared, rows from the north
};

// Paints tiles on a thread of its own. They are transparent outside of the theatre's box.
class Relief {
public:
    // Null, with a message, if the directory is not a theatre. One without photographs has the look
    // of the night.
    [[nodiscard]] static std::unique_ptr<Relief> open(const std::filesystem::path& theatre,
                                                      Look look, std::string& error);
    Relief(const Relief&) = delete;
    Relief& operator=(const Relief&) = delete;
    Relief(Relief&&) = delete;
    Relief& operator=(Relief&&) = delete;
    ~Relief();

    [[nodiscard]] Look look() const noexcept { return look_; }
    [[nodiscard]] const Box& box() const noexcept { return box_; }
    [[nodiscard]] const std::vector<terrain::RunwayInfo>& runways() const noexcept {
        return runways_;
    }

    // Paint these, in this order, instead of what was asked for before and has not been begun.
    // What is ready, but not taken yet, is not painted again.
    void request(std::vector<Tile> tiles);
    // At most so many of those that are ready.
    [[nodiscard]] std::vector<Picture> take(std::size_t most);
    // Until all that was asked for is ready.
    void wait();

private:
    Relief(std::unique_ptr<terrain::Theatre> theatre, Look look);
    void run();

    std::unique_ptr<terrain::Theatre> theatre_;  // the thread's alone, once it runs
    Look look_;
    Box box_;
    std::vector<terrain::RunwayInfo> runways_;

    std::mutex mutex_;  // guards what follows
    std::condition_variable changed_;
    std::vector<Tile> wanted_;  // the next one last
    std::optional<Tile> painting_;
    std::vector<Picture> ready_;
    bool stop_ = false;

    std::thread thread_;
};

}  // namespace viper::map
