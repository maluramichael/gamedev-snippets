// Shared controls of all demos: chips (the clickable buttons) and the row layout that places them.
// Header only, builds on hud.hpp. The look is the one every demo already had, so a demo that switches over
// to it renders the same pixels: card with hard shadow, teal when selected, soft teal under the mouse, bold
// label centered in the chip.
//
//   gd::ui::ChipRow row(16.0F, 476.0F, 34.0F);                       // x, y, height of the first row
//   SDL_FRect a = row.add(hud, "1 Hand-set rings");                  // width = label + 24 px padding
//   SDL_FRect b = row.gap(8.0F).add(hud, "2 Bid curves");            // extra space before the next chip
//   gd::ui::drawChip(r, hud, a, "1 Hand-set rings", {.on = isOn, .hot = gd::ui::inside(mouse, a)});
#pragma once

#include <SDL3/SDL.h>

#include <string_view>

#include "hud.hpp"

namespace gd::ui {

inline bool inside(SDL_FPoint p, const SDL_FRect& r) { return SDL_PointInRectFloat(&p, &r); }

struct ChipState {
    bool on = false;       // selected: teal fill, white label
    bool hot = false;      // mouse over it: soft teal. Pass false to switch hover off
    bool enabled = true;   // false: paper fill, muted edge and label, never hot
};

inline void drawChip(SDL_Renderer* r, const Hud& hud, const SDL_FRect& rect, std::string_view label, ChipState s = {}) {
    const Color fill = !s.enabled ? kPaper : s.on ? kTeal : s.hot ? kTealSoft : kWhite;
    const Color ink = !s.enabled ? kMuted : s.on ? kWhite : kInk;
    card(r, rect.x, rect.y, rect.w, rect.h, fill, s.enabled ? kInk : kMuted);
    const float ty = rect.y + (rect.h - hud.lineHeight(Hud::Style::Bold)) / 2.0F;
    const float tx = rect.x + (rect.w - hud.width(label, Hud::Style::Bold)) / 2.0F;
    hud.text(r, tx, ty, label, ink, Hud::Style::Bold);
}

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
