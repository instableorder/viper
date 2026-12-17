#include <viper/core/log.hpp>
#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <RmlUi_Platform_SDL.h>

namespace viper::ui {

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

Ui::Ui(SDL_Window* window, Rml::RenderInterface& render,
       std::span<const std::filesystem::path> fonts)
    : window_(window),
      system_(std::make_unique<System>(window)),
      clicks_(std::make_unique<Clicks>(*this)) {
    Rml::SetSystemInterface(system_.get());
    Rml::SetRenderInterface(&render);
    if (!Rml::Initialise()) {
        VIPER_LOG_ERROR("ui", "RmlUi failed to initialise");
        return;
    }
    bool first = true;
    for (const std::filesystem::path& f : fonts) {
        if (!Rml::LoadFontFace(f.string(), first)) {
            VIPER_LOG_ERROR("ui", "cannot load font {}", f.string());
        }
        first = false;
    }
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

void Ui::update(int width, int height, float scale) {
    if (context_ == nullptr) {
        return;
    }
    const Rml::Vector2i size{width, height};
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
