// viper_ui_shot: the UI's screens as pictures, without a GPU or a window.
//
//   viper_ui_shot DATA_DIR OUT_DIR [DOCUMENT.rml...]
//
// Draws every document in DATA_DIR/ui and the ones named, 1920 x 1080, to
// OUT_DIR/ui-<name>.png. Fails (exit 1) if RmlUi complains about anything, if a
// document has text that RmlUi drops without a word, or if one needs what the
// game's renderer cannot draw (soft_render.hpp).
#include "soft_render.hpp"

#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <algorithm>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <vector>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

namespace {

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;
constexpr int kChannels = 3;
constexpr int kRowBytes = kWidth * kChannels;

class Complaints final : public Rml::SystemInterface {
public:
    bool LogMessage(Rml::Log::Type type, const Rml::String& message) override {
        if (type == Rml::Log::LT_ERROR || type == Rml::Log::LT_ASSERT ||
            type == Rml::Log::LT_WARNING) {
            ++count_;
            std::fprintf(stderr, "RmlUi: %s\n", message.c_str());
        }
        return true;
    }
    [[nodiscard]] int count() const noexcept { return count_; }

private:
    int count_ = 0;
};

std::vector<std::filesystem::path> screens(const std::filesystem::path& folder) {
    std::vector<std::filesystem::path> found;
    for (const std::filesystem::directory_entry& f : std::filesystem::directory_iterator(folder)) {
        if (f.path().extension() == ".rml") {
            found.push_back(f.path());
        }
    }
    std::sort(found.begin(), found.end());
    return found;
}

// RmlUi lays out only the elements in a flex container, and says nothing about
// text that stands beside them. False (printed) if there is any.
bool all_text_shows(Rml::ElementDocument& document) {
    Rml::ElementList texts;
    Rml::ElementUtilities::GetElementsByTagName(texts, &document, "#text");
    bool all = true;
    for (Rml::Element* e : texts) {
        const auto* text = rmlui_dynamic_cast<Rml::ElementText*>(e);
        const Rml::Element* parent = e->GetParentNode();
        const bool blank =
            text == nullptr || Rml::StringUtilities::StripWhitespace(text->GetText()).empty();
        if (!blank && parent != nullptr &&
            parent->GetComputedValues().display() == Rml::Style::Display::Flex) {
            std::fprintf(stderr,
                         "%s: \"%s\" stands directly in a flex container and is not drawn\n",
                         document.GetSourceURL().c_str(), text->GetText().c_str());
            all = false;
        }
    }
    return all;
}

// False (printed) if there is no picture, or not the one the game would show.
bool shoot(Rml::Context& context, viper::tests::SoftRender& render,
           const std::filesystem::path& document, const std::filesystem::path& png) {
    const Rml::Colourb world{92, 108, 132};  // where a screen lets it show through
    render.begin(world);
    Rml::ElementDocument* shown = context.LoadDocument(document.string());
    if (shown == nullptr) {
        std::fprintf(stderr, "cannot load %s\n", document.string().c_str());
        return false;
    }
    shown->Show();
    context.Update();
    const bool complete = all_text_shows(*shown);
    context.Render();
    context.UnloadDocument(shown);
    context.Update();
    const std::vector<std::uint8_t> picture = render.picture();
    if (stbi_write_png(png.string().c_str(), kWidth, kHeight, kChannels, picture.data(),
                       kRowBytes) == 0) {
        std::fprintf(stderr, "cannot write %s\n", png.string().c_str());
        return false;
    }
    for (const std::string& feature : render.unsupported()) {
        std::fprintf(stderr, "%s: the game cannot draw %s\n", document.string().c_str(),
                     feature.c_str());
    }
    std::printf("%s\n", png.string().c_str());
    return complete && render.unsupported().empty();
}

int run(const std::filesystem::path& data, const std::filesystem::path& out,
        std::vector<std::filesystem::path> documents) {
    const std::vector<std::filesystem::path> of_the_game = screens(data / "ui");
    documents.insert(documents.begin(), of_the_game.begin(), of_the_game.end());
    std::filesystem::create_directories(out);

    // Both outlive RmlUi.
    Complaints complaints;
    viper::tests::SoftRender render{kWidth, kHeight};
    Rml::SetSystemInterface(&complaints);
    Rml::SetRenderInterface(&render);
    if (!Rml::Initialise()) {
        return 1;
    }
    viper::ui::load_fonts(data);
    Rml::Context* context = Rml::CreateContext("shot", {kWidth, kHeight});
    bool ok = context != nullptr && !of_the_game.empty();
    if (context != nullptr) {
        for (const std::filesystem::path& d : documents) {
            ok = shoot(*context, render, d, out / ("ui-" + d.stem().string() + ".png")) && ok;
        }
    }
    Rml::Shutdown();
    return ok && complaints.count() == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s DATA_DIR OUT_DIR [DOCUMENT.rml...]\n", argv[0]);
        return 2;
    }
    try {
        return run(argv[1], argv[2], {argv + 3, argv + argc});
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 2;
    }
}
