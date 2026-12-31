#include <viper/core/log.hpp>
#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <RmlUi_Platform_SDL.h>
#include <algorithm>
#include <array>
#include <string_view>

namespace viper::ui {

namespace {

constexpr std::array<std::string_view, 4> kFonts{
    "b612/B612-Regular.ttf",  // also stands in for glyphs the others lack
    "b612/B612-Bold.ttf",
    "routed-gothic/routed-gothic.ttf",
    "routed-gothic/routed-gothic-wide.ttf",
};

}  // namespace

void load_fonts(const std::filesystem::path& data) {
    for (const std::string_view font : kFonts) {
        (void)Rml::LoadFontFace((data / "fonts" / font).string(), font == kFonts.front());
    }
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

class Ui::Clicks final : public Rml::EventListener {
public:
    explicit Clicks(Ui& ui) : ui_(ui) {}
    void ProcessEvent(Rml::Event& event) override {
        // The clicked element, or the nearest ancestor with an id (a
        // click on a button's text lands on the button's child).
        Rml::Element* doc = event.GetTargetElement() != nullptr
                                ? event.GetTargetElement()->GetOwnerDocument()
                                : nullptr;
        for (Rml::Element* e = event.GetTargetElement(); e != nullptr && e != doc;
             e = e->GetParentNode()) {
            if (!e->GetId().empty()) {
                if (ui_.on_click_) {
                    ui_.on_click_(e->GetId());
                }
                return;
            }
        }
    }

private:
    Ui& ui_;
};

Ui::Ui(SDL_Window* window, Rml::RenderInterface& render, const std::filesystem::path& data)
    : window_(window),
      system_(std::make_unique<System>(window)),
      clicks_(std::make_unique<Clicks>(*this)) {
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

Rml::ElementDocument* Ui::show(const std::filesystem::path& rml) {
    if (context_ == nullptr) {
        return nullptr;
    }
    Rml::ElementDocument* doc = context_->LoadDocument(rml.string());
    if (doc == nullptr) {
        VIPER_LOG_ERROR("ui", "cannot load {}", rml.string());
        return nullptr;
    }
    doc->AddEventListener(Rml::EventId::Click, clicks_.get());
    doc->Show();
    return doc;
}

void Ui::hide(Rml::ElementDocument* doc) {
    if (doc != nullptr) {
        doc->Hide();
    }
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

bool Ui::handle_event(SDL_Event& event) {
    if (context_ == nullptr || !visible()) {
        return false;
    }
    // RmlSDL returns true when the event should keep propagating.
    return !RmlSDL::InputEventHandler(context_, window_, event);
}

void Ui::update(int width, int height) {
    if (context_ == nullptr) {
        return;
    }
    const Rml::Vector2i size{width, height};
    const float scale = std::max(
        0.75F, std::min(static_cast<float>(width) / 1920.0F, static_cast<float>(height) / 1080.0F));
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
