// The chip of ui.hpp for the GPU demos: same look, drawn with gd::gl::Hud instead of SDL_Renderer. Web build only, like gl.hpp.
//
//   gd::ui::drawChip(hud, rect, "wireframe", {.on = app.wireframe});
#pragma once

#include <string_view>

#include "gl.hpp"
#include "ui.hpp"

namespace gd::ui {

inline void drawChip(gl::Hud& hud, const SDL_FRect& rect, std::string_view label, ChipState s = {}) {
    const ChipLook look = chipLook(s);
    hud.card(rect.x, rect.y, rect.w, rect.h, look.fill, look.edge);
    const float ty = rect.y + (rect.h - hud.lineHeight(gl::Hud::Style::Bold)) / 2.0F;
    const float tx = rect.x + (rect.w - hud.width(label, gl::Hud::Style::Bold)) / 2.0F;
    hud.text(tx, ty, label, look.ink, gl::Hud::Style::Bold);
}

}  // namespace gd::ui
