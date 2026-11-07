// Shared controls of all demos: chips (the clickable buttons) and the row layout that places them.
// Header only, builds on hud.hpp. The look is the one every demo already had, so a demo that switches over
// to it renders the same pixels: card with hard shadow, teal when selected, soft teal under the mouse, bold
// label centered in the chip.
//
//   gd::ui::ChipRow row(16.0F, 476.0F, 34.0F);                       // x, y, height of the first row
//   SDL_FRect a = row.add(hud, "1 Hand-set rings");                  // width = label + 24 px padding
//   SDL_FRect b = row.gap(8.0F).add(hud, "2 Bid curves");            // extra space before the next chip
//   gd::ui::drawChip(r, hud, a, "1 Hand-set rings", {.on = isOn, .hot = gd::ui::inside(mouse, a)});
//   gd::ui::drawChip(r, hud, b, "2 Naive", {.on = naive, .fill = gd::kOrange});   // orange instead of teal while on
//
// `row.x()` is the cursor, for a label that sits between two chips. GPU demos (gl.hpp) include ui_gl.hpp for the same chip.
#pragma once

#include <SDL3/SDL.h>

#include <optional>
#include <string_view>

#include "hud.hpp"

namespace gd::ui {

inline bool inside(SDL_FPoint p, const SDL_FRect& r) { return SDL_PointInRectFloat(&p, &r); }

/// The look of a chip follows from its state. `fill`, `edge` and `ink` override one color of that look when a demo needs it,
/// for example an orange chip while the naive version is on (`.on = true, .fill = kOrange`), or an off chip that is orange
/// with a white label (`.fill = kOrange, .ink = kWhite`). Geometry, shadow and the centered label stay the same.
struct ChipState {
    bool on = false;       // selected: teal fill, white label
    bool hot = false;      // mouse over it: soft teal. Pass false to switch hover off
    bool enabled = true;   // false: paper fill, muted edge and label, never hot
    std::optional<Color> fill;
    std::optional<Color> edge;
    std::optional<Color> ink;
};

/// The three colors of a chip. `drawChip` for the SDL renderer and the GL variant in ui_gl.hpp both take them from here.
struct ChipLook {
    Color fill;
    Color edge;
    Color ink;
};

inline ChipLook chipLook(const ChipState& s) {
    return {s.fill.value_or(!s.enabled ? kPaper : s.on ? kTeal : s.hot ? kTealSoft : kWhite),
            s.edge.value_or(s.enabled ? kInk : kMuted),
            s.ink.value_or(!s.enabled ? kMuted : s.on ? kWhite : kInk)};
}

inline void drawChip(SDL_Renderer* r, const Hud& hud, const SDL_FRect& rect, std::string_view label, ChipState s = {}) {
    const ChipLook look = chipLook(s);
    card(r, rect.x, rect.y, rect.w, rect.h, look.fill, look.edge);
    const float ty = rect.y + (rect.h - hud.lineHeight(Hud::Style::Bold)) / 2.0F;
    const float tx = rect.x + (rect.w - hud.width(label, Hud::Style::Bold)) / 2.0F;
    hud.text(r, tx, ty, label, look.ink, Hud::Style::Bold);
}

/// Look of a horizontal slider. Everything but the track position and the value fraction follows from the state.
struct SliderState {
    bool held = false;     // knob is being dragged: teal knob
    bool dimmed = false;   // slider has no effect right now: no teal fill, muted knob edge (never hidden)
    std::optional<Color> heldFill;  // knob color while held, for example kOrange on the naive side
};

inline constexpr float kSliderTrackH = 4.0F;
inline constexpr float kSliderKnobW = 14.0F;
inline constexpr float kSliderKnobH = 24.0F;

/// Track `x`, `cy` (vertical center) and width `w`, value as fraction `t` in 0..1. Label and value text are the demo's own.
inline void drawSlider(SDL_Renderer* r, float x, float cy, float w, float t, SliderState s = {}) {
    t = t < 0.0F ? 0.0F : t > 1.0F ? 1.0F : t;
    fillRect(r, x, cy - kSliderTrackH / 2.0F, w, kSliderTrackH, kGrid);
    strokeRect(r, x, cy - kSliderTrackH / 2.0F, w, kSliderTrackH, kMuted);
    if (!s.dimmed) fillRect(r, x, cy - kSliderTrackH / 2.0F, w * t, kSliderTrackH, kTeal);
    const Color knob = s.held ? s.heldFill.value_or(kTeal) : kWhite;
    card(r, x + w * t - kSliderKnobW / 2.0F, cy - kSliderKnobH / 2.0F, kSliderKnobW, kSliderKnobH, knob, s.dimmed ? kMuted : kInk);
}

/// Where a click grabs the knob or the track: the knob's height, a little wider than the track on both ends.
inline SDL_FRect sliderHit(float x, float cy, float w) { return SDL_FRect{x - 8.0F, cy - kSliderKnobH / 2.0F, w + 16.0F, kSliderKnobH}; }

/// Places chips left to right. `gap` adds space before the next chip, `newRow` goes back to the left edge.
class ChipRow {
public:
    ChipRow(float x, float y, float height, float padding = 24.0F) : left_(x), x_(x), y_(y), height_(height), padding_(padding) {}

    ChipRow& gap(float dx) {
        x_ += dx;
        return *this;
    }

    ChipRow& newRow(float y) {
        x_ = left_;
        y_ = y;
        return *this;
    }

    /// Where the next chip would start, for labels that sit between chips.
    float x() const { return x_; }

    /// A chip of a given width at the current position.
    SDL_FRect place(float width) {
        const SDL_FRect rect{x_, y_, width, height_};
        x_ += width;
        return rect;
    }

    /// A chip as wide as its bold label plus the padding on both sides.
    SDL_FRect add(const Hud& hud, std::string_view label) { return place(hud.width(label, Hud::Style::Bold) + padding_); }

private:
    float left_;
    float x_;
    float y_;
    float height_;
    float padding_;
};

}  // namespace gd::ui
