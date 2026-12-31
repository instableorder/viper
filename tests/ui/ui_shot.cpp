// viper_ui_shot: the UI's screens as pictures, without a GPU or a window.
//
//   viper_ui_shot DATA_DIR THEATRE_DIR OUT_DIR [DOCUMENT.rml...]
//
// Draws the game's menus with example data, the map of the theatre, and the documents named, 1920 x
// 1080, to OUT_DIR/ui-<name>.png. Fails (exit 1) if RmlUi complains about
// anything, if a document has text that RmlUi drops without a word, if one needs
// what the game's renderer cannot draw (soft_render.hpp), or if a document in
// DATA_DIR/ui has no picture.
#include "menu.hpp"
#include "soft_render.hpp"

#include <viper/map/relief.hpp>
#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <format>
#include <memory>
#include <set>
#include <string>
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

// Pictures of what the context shows.
class Camera {
public:
    Camera(Rml::Context& context, viper::tests::SoftRender& render, std::filesystem::path folder)
        : context_(context), render_(render), folder_(std::move(folder)) {}

    void shoot(const std::string& name) {
        const Rml::Colourb world{92, 108, 132};  // where a screen lets it show through
        render_.begin(world);
        context_.Update();
        for (int i = 0; i < context_.GetNumDocuments(); ++i) {
            Rml::ElementDocument* const document = context_.GetDocument(i);
            if (document->IsVisible()) {
                ok_ = all_text_shows(*document) && ok_;
                shown_.insert(std::filesystem::path{document->GetSourceURL()}.filename().string());
            }
        }
        context_.Render();
        const std::filesystem::path png = folder_ / std::format("ui-{}.png", name);
        const std::vector<std::uint8_t> picture = render_.picture();
        if (stbi_write_png(png.string().c_str(), kWidth, kHeight, kChannels, picture.data(),
                           kRowBytes) == 0) {
            fail("cannot write " + png.string());
        }
        for (const std::string& feature : render_.unsupported()) {
            fail(std::format("{}: the game cannot draw {}", name, feature));
        }
        std::printf("%s\n", png.string().c_str());
    }

    void fail(const std::string& why) {
        std::fprintf(stderr, "%s\n", why.c_str());
        ok_ = false;
    }

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] bool has_shown(const std::string& document) const {
        return shown_.contains(document);
    }

private:
    Rml::Context& context_;
    viper::tests::SoftRender& render_;
    std::filesystem::path folder_;
    std::set<std::string> shown_;  // file names
    bool ok_ = true;
};

// The map draws what is painted, so wait for it: first for the tiles that are asked for once it
// has its size, then until all of them are taken over.
void settle(Rml::Context& context, viper::map::Relief& relief) {
    constexpr int kUpdates = 40;
    for (int i = 0; i < kUpdates; ++i) {
        context.Update();
        relief.wait();
    }
}

void shoot_menus(Rml::Context& context, Camera& camera, const std::filesystem::path& data,
                 viper::map::Relief& relief) {
    viper::app::Menu menu{
        context,
        data,
        {{"18:30", "VIPER 11", "LOCAL", "RUNWAY 03L", "CLEAN"},
         {"18:30", "VIPER 21", "NORTH RANGES", "AIR, 20,000 FT", "CLEAN"},
         {"18:30", "VIPER 31", "INTERCEPT, 1 V 1", "AIR, 20,000 FT", "2 KESTREL"}},
        &relief};
    menu.show_main();
    camera.shoot("main_menu");
    menu.show_main("data/fm/stores/kestrel.csv cannot be read");
    camera.shoot("main_menu-problem");
    menu.show_pause("18:42", "12:27");
    camera.shoot("pause");
    menu.show_cover();
    camera.shoot("cover");
    menu.show_main();
    menu.show_map();
    context.ProcessMouseMove(kWidth / 3, kHeight / 3, 0);
    settle(context, relief);
    menu.show_position(menu.under_mouse(), 1091.0);
    camera.shoot("map");
    context.ProcessMouseWheel(-6.0F, 0);
    settle(context, relief);
    menu.show_position(menu.under_mouse(), 1091.0);
    camera.shoot("map-closer");
}

int run(const std::filesystem::path& data, const std::filesystem::path& theatre,
        const std::filesystem::path& out, const std::vector<std::filesystem::path>& documents) {
    std::filesystem::create_directories(out);

    std::string error;
    const std::unique_ptr<viper::map::Relief> relief =
        viper::map::Relief::open(theatre, viper::map::Look::Photos, error);
    if (relief == nullptr) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    // Both outlive RmlUi.
    Complaints complaints;
    viper::tests::SoftRender render{kWidth, kHeight};
    Rml::SetSystemInterface(&complaints);
    Rml::SetRenderInterface(&render);
    if (!Rml::Initialise()) {
        return 1;
    }
    viper::ui::load_fonts(data);
    bool ok = false;
    Rml::Context* const context = Rml::CreateContext("shot", {kWidth, kHeight});
    if (context != nullptr) {
        Camera camera{*context, render, out};
        shoot_menus(*context, camera, data, *relief);
        for (const std::filesystem::path& d : documents) {
            Rml::ElementDocument* const document = context->LoadDocument(d.string());
            if (document == nullptr) {
                camera.fail("cannot load " + d.string());
                continue;
            }
            document->Show();
            camera.shoot(d.stem().string());
            document->Close();
        }
        for (const std::filesystem::directory_entry& f :
             std::filesystem::directory_iterator(data / "ui")) {
            const std::string name = f.path().filename().string();
            if (f.path().extension() == ".rml" && !camera.has_shown(name)) {
                camera.fail("no picture of " + name);
            }
        }
        ok = camera.ok();
    }
    Rml::Shutdown();
    return ok && complaints.count() == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: %s DATA_DIR THEATRE_DIR OUT_DIR [DOCUMENT.rml...]\n", argv[0]);
        return 2;
    }
    try {
        return run(argv[1], argv[2], argv[3], {argv + 4, argv + argc});
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 2;
    }
}
