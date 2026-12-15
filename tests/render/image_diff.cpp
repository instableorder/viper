// viper_image_diff: compare a screenshot with a reference image.
//
//   viper_image_diff ACTUAL.png REFERENCE.png [MAX_MEAN] [MAX_SHARE]
//
// Both must be the same size. Prints the mean absolute difference per
// channel (0..255) and the share of pixels where any channel differs by
// more than 16. Fails (exit 1) when the mean exceeds MAX_MEAN (default 0.5)
// or the share exceeds MAX_SHARE (default 0.001, a tenth of a percent).
//
// The CI screenshots are taken with the sim paused, so two runs on the same
// machine give the same pixels; the defaults leave room for small driver
// differences and still catch a change of anti-aliasing or a broken pass.
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stb_image.h>
#include <string>

namespace {

struct Freer {
    void operator()(stbi_uc* p) const noexcept { stbi_image_free(p); }
};
using Pixels = std::unique_ptr<stbi_uc, Freer>;

Pixels load(const char* path, int& w, int& h) {
    int n = 0;
    Pixels p{stbi_load(path, &w, &h, &n, 3)};
    if (!p) {
        std::fprintf(stderr, "cannot read %s: %s\n", path, stbi_failure_reason());
    }
    return p;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3 || argc > 5) {
        std::fprintf(stderr, "usage: %s ACTUAL.png REFERENCE.png [MAX_MEAN] [MAX_SHARE]\n",
                     argv[0]);
        return 2;
    }
    const double max_mean = argc > 3 ? std::strtod(argv[3], nullptr) : 0.5;
    const double max_share = argc > 4 ? std::strtod(argv[4], nullptr) : 0.001;
    int aw = 0, ah = 0, rw = 0, rh = 0;
    const Pixels a = load(argv[1], aw, ah);
    const Pixels r = load(argv[2], rw, rh);
    if (!a || !r) {
        return 2;
    }
    if (aw != rw || ah != rh) {
        std::fprintf(stderr, "size differs: %dx%d vs %dx%d\n", aw, ah, rw, rh);
        return 1;
    }
    const std::size_t pixels = static_cast<std::size_t>(aw) * static_cast<std::size_t>(ah);
    double sum = 0.0;
    std::size_t over = 0;
    for (std::size_t i = 0; i < pixels; ++i) {
        int worst = 0;
        for (std::size_t c = 0; c < 3; ++c) {
            const int d = std::abs(int{a.get()[i * 3 + c]} - int{r.get()[i * 3 + c]});
            sum += d;
            worst = d > worst ? d : worst;
        }
        over += worst > 16 ? 1U : 0U;
    }
    const double mean = sum / static_cast<double>(pixels * 3);
    const double share = static_cast<double>(over) / static_cast<double>(pixels);
    const bool ok = mean <= max_mean && share <= max_share;
    std::printf(
        "%s: mean difference %.3f (max %.3f), %.3f%% of pixels differ by more than 16 "
        "(max %.3f%%): %s\n",
        argv[1], mean, max_mean, share * 100.0, max_share * 100.0, ok ? "ok" : "FAIL");
    return ok ? 0 : 1;
}
