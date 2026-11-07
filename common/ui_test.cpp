// Tests for common/ui.hpp. The row layout is plain arithmetic, the chip is drawn with SDL's software renderer
// into a surface (no window, no video driver) and checked pixel by pixel.
#undef NDEBUG
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

#include "ui.hpp"

namespace {

bool near(float a, float b, float eps = 1e-4F) { return std::fabs(a - b) <= eps; }

bool sameColor(Uint8 r, Uint8 g, Uint8 b, gd::Color c) { return r == c.r && g == c.g && b == c.b; }

void testChipRow() {
    gd::ui::ChipRow row(16.0F, 100.0F, 30.0F);
    const SDL_FRect a = row.place(50.0F);
    assert(near(a.x, 16.0F) && near(a.y, 100.0F) && near(a.w, 50.0F) && near(a.h, 30.0F));
    const SDL_FRect b = row.place(40.0F);
    assert(near(b.x, 66.0F));  // directly behind the first chip, no gap by itself
    const SDL_FRect c = row.gap(8.0F).place(10.0F);
    assert(near(c.x, 106.0F + 8.0F));
    const SDL_FRect d = row.newRow(140.0F).place(20.0F);
    assert(near(d.x, 16.0F) && near(d.y, 140.0F));
    const SDL_FRect e = row.place(20.0F);
    assert(near(e.x, 36.0F) && near(e.y, 140.0F));  // the new row keeps its y until the next newRow
}

void testGapIsAdditiveAndMayBeZero() {
    gd::ui::ChipRow row(0.0F, 0.0F, 10.0F);
    row.gap(0.0F);
    const SDL_FRect a = row.place(5.0F);
    assert(near(a.x, 0.0F));
    row.gap(2.0F).gap(3.0F);
    assert(near(row.place(1.0F).x, 10.0F));  // 5 + 2 + 3
}

void testInside() {
    const SDL_FRect r{10.0F, 20.0F, 30.0F, 40.0F};
    assert(gd::ui::inside({25.0F, 40.0F}, r));
    assert(!gd::ui::inside({5.0F, 40.0F}, r));    // left of it
    assert(!gd::ui::inside({25.0F, 70.0F}, r));   // below it
    assert(!gd::ui::inside({-100.0F, -100.0F}, r));  // the "no mouse" parking spot the demos use
}

struct Canvas {
    SDL_Surface* surface = SDL_CreateSurface(200, 80, SDL_PIXELFORMAT_RGBA32);
    SDL_Renderer* renderer = SDL_CreateSoftwareRenderer(surface);
    gd::Hud hud;

    Canvas() {
        assert(surface != nullptr && renderer != nullptr);
        assert(hud.load(renderer));
    }
    ~Canvas() {
        hud.destroy();
        SDL_DestroyRenderer(renderer);
        SDL_DestroySurface(surface);
    }

    void clear() {
        gd::fillRect(renderer, 0.0F, 0.0F, 200.0F, 80.0F, gd::Color{255, 0, 255});  // a color no chip uses
    }

    // Reads one pixel of what was drawn so far.
    SDL_Color at(int x, int y) {
        SDL_Surface* shot = SDL_RenderReadPixels(renderer, nullptr);
        assert(shot != nullptr);
        Uint8 r = 0, g = 0, b = 0, a = 0;
        assert(SDL_ReadSurfacePixel(shot, x, y, &r, &g, &b, &a));
        SDL_DestroySurface(shot);
        return SDL_Color{r, g, b, a};
    }
};

// The corner pixel just inside the chip is plain fill, far from the label.
bool fillIs(Canvas& cv, const SDL_FRect& chip, gd::Color want) {
    const SDL_Color p = cv.at(static_cast<int>(chip.x) + 3, static_cast<int>(chip.y) + 3);
    return sameColor(p.r, p.g, p.b, want);
}

void testChipColors() {
    Canvas cv;
    const SDL_FRect chip{10.0F, 10.0F, 120.0F, 34.0F};

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {});
    assert(fillIs(cv, chip, gd::kWhite));

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {.hot = true});
    assert(fillIs(cv, chip, gd::kTealSoft));

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {.on = true, .hot = true});
    assert(fillIs(cv, chip, gd::kTeal));  // selected wins over hover

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {.on = true, .hot = true, .enabled = false});
    assert(fillIs(cv, chip, gd::kPaper));  // disabled wins over everything
}

void testChipColorOverrides() {
    Canvas cv;
    const SDL_FRect chip{10.0F, 10.0F, 120.0F, 34.0F};

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {.on = true, .fill = gd::kOrange});
    assert(fillIs(cv, chip, gd::kOrange));  // the override replaces the teal of the selected state

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {.enabled = false, .fill = gd::kWhite});
    assert(fillIs(cv, chip, gd::kWhite));  // a disabled chip with a white fill, as some demos draw it

    // The edge color shows on the left border column, the label color shows on some pixel inside.
    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {.edge = gd::kOrange});
    const SDL_Color edge = cv.at(static_cast<int>(chip.x), static_cast<int>(chip.y) + 10);
    assert(sameColor(edge.r, edge.g, edge.b, gd::kOrange));

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "WWWW", {.ink = gd::kOrange});
    bool foundInk = false;
    for (int y = static_cast<int>(chip.y) + 3; y < static_cast<int>(chip.y + chip.h) - 3 && !foundInk; ++y) {
        for (int x = static_cast<int>(chip.x) + 3; x < static_cast<int>(chip.x + chip.w) - 3; ++x) {
            const SDL_Color p = cv.at(x, y);
            if (sameColor(p.r, p.g, p.b, gd::kOrange)) {
                foundInk = true;
                break;
            }
        }
    }
    assert(foundInk);

    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {.on = true});
    assert(fillIs(cv, chip, gd::kTeal));  // without overrides nothing changed
}

bool sameLook(gd::ui::ChipLook a, gd::Color fill, gd::Color edge, gd::Color ink) {
    const auto eq = [](gd::Color x, gd::Color y) { return x.r == y.r && x.g == y.g && x.b == y.b && x.a == y.a; };
    return eq(a.fill, fill) && eq(a.edge, edge) && eq(a.ink, ink);
}

// The GPU chip (ui_gl.hpp) takes its colors from chipLook, so the table of states is tested here without a GL context.
void testChipLook() {
    assert(sameLook(gd::ui::chipLook({}), gd::kWhite, gd::kInk, gd::kInk));
    assert(sameLook(gd::ui::chipLook({.hot = true}), gd::kTealSoft, gd::kInk, gd::kInk));
    assert(sameLook(gd::ui::chipLook({.on = true, .hot = true}), gd::kTeal, gd::kInk, gd::kWhite));
    assert(sameLook(gd::ui::chipLook({.on = true, .enabled = false}), gd::kPaper, gd::kMuted, gd::kMuted));
    assert(sameLook(gd::ui::chipLook({.on = true, .fill = gd::kOrange}), gd::kOrange, gd::kInk, gd::kWhite));
    assert(sameLook(gd::ui::chipLook({.edge = gd::kOrange, .ink = gd::kTealDark}), gd::kWhite, gd::kOrange, gd::kTealDark));
}

void testSlider() {
    Canvas cv;
    const float x = 20.0F, cy = 40.0F, w = 100.0F;
    cv.clear();
    gd::ui::drawSlider(cv.renderer, x, cy, w, 0.5F);
    SDL_Color p = cv.at(30, 40);  // left of the knob, inside the filled part of the track
    assert(sameColor(p.r, p.g, p.b, gd::kTeal));
    p = cv.at(100, 40);  // right of the knob, empty part
    assert(sameColor(p.r, p.g, p.b, gd::kGrid));
    p = cv.at(70, 33);  // inside the knob (center x 70), off the track
    assert(sameColor(p.r, p.g, p.b, gd::kWhite));
    p = cv.at(70, 28 + 0);  // the knob's top edge row (cy - 12 = 28) is the ink edge
    assert(sameColor(p.r, p.g, p.b, gd::kInk));

    cv.clear();
    gd::ui::drawSlider(cv.renderer, x, cy, w, 0.5F, {.held = true});
    p = cv.at(70, 33);
    assert(sameColor(p.r, p.g, p.b, gd::kTeal));

    cv.clear();
    gd::ui::drawSlider(cv.renderer, x, cy, w, 0.5F, {.held = true, .heldFill = gd::kOrange});
    p = cv.at(70, 33);
    assert(sameColor(p.r, p.g, p.b, gd::kOrange));

    cv.clear();
    gd::ui::drawSlider(cv.renderer, x, cy, w, 0.5F, {.dimmed = true});
    p = cv.at(30, 40);
    assert(sameColor(p.r, p.g, p.b, gd::kGrid));  // no teal fill when dimmed
    p = cv.at(70, 28);
    assert(sameColor(p.r, p.g, p.b, gd::kMuted));

    // A value outside 0..1 is clamped: the knob stays on the track and nothing is drawn outside it.
    cv.clear();
    gd::ui::drawSlider(cv.renderer, x, cy, w, 2.0F);
    p = cv.at(static_cast<int>(x + w) + 20, 33);
    assert(sameColor(p.r, p.g, p.b, gd::Color{255, 0, 255}));
    cv.clear();
    gd::ui::drawSlider(cv.renderer, x, cy, w, -1.0F);
    p = cv.at(static_cast<int>(x) - 20, 33);
    assert(sameColor(p.r, p.g, p.b, gd::Color{255, 0, 255}));

    const SDL_FRect hit = gd::ui::sliderHit(x, cy, w);
    assert(gd::ui::inside({x - 5.0F, cy}, hit) && gd::ui::inside({x + w + 5.0F, cy}, hit));
    assert(!gd::ui::inside({x - 20.0F, cy}, hit) && !gd::ui::inside({x + 50.0F, cy + 30.0F}, hit));
}

void testChipRowExposesTheCursor() {
    gd::ui::ChipRow row(16.0F, 0.0F, 30.0F);
    assert(near(row.x(), 16.0F));
    row.place(50.0F);
    assert(near(row.x(), 66.0F));
    row.gap(10.0F);
    assert(near(row.x(), 76.0F));  // the label that sits here starts at 76
    row.newRow(40.0F);
    assert(near(row.x(), 16.0F));
}

void testChipLabelIsCenteredAndInsideTheChip() {
    Canvas cv;
    const SDL_FRect chip{10.0F, 10.0F, 120.0F, 34.0F};
    cv.clear();
    gd::ui::drawChip(cv.renderer, cv.hud, chip, "Chip", {});
    // Collect the columns and rows that hold ink: the label is white-on-ink pixels, the edge is ink too, so look inside the edge.
    int minX = 1000, maxX = -1, minY = 1000, maxY = -1;
    for (int y = static_cast<int>(chip.y) + 3; y < static_cast<int>(chip.y + chip.h) - 3; ++y) {
        for (int x = static_cast<int>(chip.x) + 3; x < static_cast<int>(chip.x + chip.w) - 3; ++x) {
            const SDL_Color p = cv.at(x, y);
            if (!sameColor(p.r, p.g, p.b, gd::kWhite)) {
                minX = std::min(minX, x);
                maxX = std::max(maxX, x);
                minY = std::min(minY, y);
                maxY = std::max(maxY, y);
            }
        }
    }
    assert(maxX >= 0);  // some label pixels exist
    const float centerX = (static_cast<float>(minX + maxX) + 1.0F) / 2.0F;
    const float centerY = (static_cast<float>(minY + maxY) + 1.0F) / 2.0F;
    assert(std::fabs(centerX - (chip.x + chip.w / 2.0F)) <= 6.0F);  // glyph cells have side bearing, so a few px of slack
    assert(std::fabs(centerY - (chip.y + chip.h / 2.0F)) <= 6.0F);
}

void testChipRowAddUsesLabelWidth() {
    Canvas cv;
    gd::ui::ChipRow row(0.0F, 0.0F, 30.0F);
    const SDL_FRect a = row.add(cv.hud, "abcd");
    assert(near(a.w, cv.hud.width("abcd", gd::Hud::Style::Bold) + 24.0F));
    gd::ui::ChipRow tight(0.0F, 0.0F, 30.0F, 10.0F);
    assert(near(tight.add(cv.hud, "abcd").w, cv.hud.width("abcd", gd::Hud::Style::Bold) + 10.0F));
}

}  // namespace

int main() {
    testChipRow();
    testGapIsAdditiveAndMayBeZero();
    testInside();
    testChipColors();
    testChipColorOverrides();
    testChipLook();
    testSlider();
    testChipRowExposesTheCursor();
    testChipLabelIsCenteredAndInsideTheChip();
    testChipRowAddUsesLabelWidth();
    std::puts("ui tests passed");
    return 0;
}
