#include <viper/core/log.hpp>
#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <RmlUi_Platform_SDL.h>
#include <algorithm>
#include <array>
#include <string_view>

namespace viper::ui {

namespace {

// RmlUi would take the weight from the file, and Barlow's Medium and SemiBold both for normal.
struct Font {
    std::string_view file;
    const char* family;
    int weight;
};
constexpr std::array<Font, 8> kFonts{{
    {"b612/B612-Regular.ttf", "B612", 400},  // also stands in for glyphs the others lack
    {"b612/B612-Bold.ttf", "B612", 700},
    {"barlow/BarlowSemiCondensed-Medium.ttf", "Barlow", 500},
    {"barlow/BarlowSemiCondensed-SemiBold.ttf", "Barlow", 600},
    {"montserrat/Montserrat-wght.ttf", "Montserrat", 700},
    {"montserrat/Montserrat-wght.ttf", "Montserrat", 800},
    {"routed-gothic/routed-gothic.ttf", "Routed Gothic", 400},
    {"routed-gothic/routed-gothic-wide.ttf", "Routed Gothic Wide", 400},
}};

}  // namespace

void load_fonts(const std::filesystem::path& data) {
    for (const Font& font : kFonts) {
        (void)Rml::LoadFontFace(
            (data / "fonts" / font.file).string(), font.family, Rml::Style::FontStyle::Normal,
            static_cast<Rml::Style::FontWeight>(font.weight), &font == kFonts.data());
    }
}

float scale_for(int width, int height) noexcept {
    return std::max(
        0.75F, std::min(static_cast<float>(width) / 1920.0F, static_cast<float>(height) / 1080.0F));
}

// RmlUi's SDL system interface (time, cursors, clipboard, text input) with
// its log going to Viper's.
class Ui::System final : public SystemInterface_SDL {
public:
    explicit System(SDL_Window* sdl_window) : SystemInterface_SDL(sdl_window) {}

    bool LogMessage(Rml::Log::Type type, const Rml::String& message) override {
        switch (type) {
            case Rml::Log::LT_ERROR:
            case Rml::Log::LT_ASSERT: VIPER_LOG_ERROR("ui", "{}", message); break;
            case Rml::Log::LT_WARNING: VIPER_LOG_WARN("ui", "{}", message); break;
            case Rml::Log::LT_INFO:
            case Rml::Log::LT_ALWAYS: VIPER_LOG_INFO("ui", "{}", message); break;
            default: VIPER_LOG_DEBUG("ui", "{}", message); break;
        }
        return true;
    }
};

Ui::Ui(SDL_Window* window, Rml::RenderInterface& render, const std::filesystem::path& data)
    : window_(window), system_(std::make_unique<System>(window)) {
    Rml::SetSystemInterface(system_.get());
    Rml::SetRenderInterface(&render);
    if (!Rml::Initialise()) {
        VIPER_LOG_ERROR("ui", "RmlUi failed to initialise");
        return;
    }
    load_fonts(data);
    context_ = Rml::CreateContext("main", Rml::Vector2i{1280, 720});
    if (context_ == nullptr) {
        VIPER_LOG_ERROR("ui", "cannot create the RmlUi context");
        return;
    }
    VIPER_LOG_INFO("ui", "RmlUi {} ready", Rml::GetVersion());
}

Ui::~Ui() {
    // Documents, textures and geometry go back through the render interface.
    Rml::Shutdown();
}

bool Ui::visible() const {
    if (context_ == nullptr) {
        return false;
    }
    for (int i = 0; i < context_->GetNumDocuments(); ++i) {
        if (context_->GetDocument(i)->IsVisible()) {
            return true;
        }
    }
    return false;
}

void Ui::handle_event(SDL_Event& event) {
    if (context_ != nullptr && (visible() || event.type == SDL_EVENT_MOUSE_MOTION)) {
        (void)RmlSDL::InputEventHandler(context_, window_, event);
    }
}

void Ui::update(int width, int height) {
    if (context_ == nullptr) {
        return;
    }
    const Rml::Vector2i size{width, height};
    const float scale = scale_for(width, height);
    if (context_->GetDimensions() != size) {
        context_->SetDimensions(size);
    }
    if (context_->GetDensityIndependentPixelRatio() != scale) {
        context_->SetDensityIndependentPixelRatio(scale);
    }
    context_->Update();
}

void Ui::render() {
    if (context_ != nullptr) {
        context_->Render();
    }
}

}  // namespace viper::ui
