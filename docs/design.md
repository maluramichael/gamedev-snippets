# Design of the demos

Every demo looks like part of the same family and like part of malura.de: light paper, a fine grid, hard-edged buttons with
an offset shadow, one mono font, teal and orange. This file says how that look is built, so a new demo (or a new session)
gets it right without copying from a random old demo. The mechanical rules for a new demo (folder, `demo.json`, tests) are in
`adding-a-demo.md`, the code for the look is in `common/hud.hpp` and `common/ui.hpp`.

If a rule here and an old demo disagree, the rule wins for new work. If you change the look on purpose, change this file and
`common/` in the same commit and run `scripts/regress.sh` so you see every demo that moves.

## Principles

1. **Light and flat.** Paper background, ink text, no dark mode, no gradients behind the UI, no rounded corners, no glow on
   controls. Depth comes from one thing only: the hard offset shadow of `gd::card`.
2. **90s/2000s, not "modern app".** Square boxes, bitmap-sharp mono text, thin 1 px ink edges.
3. **The demo is the content.** Controls are small and sit at the edge (bottom row, side panel), the thing being taught takes
   the middle. No title screens, no menus, no explanatory paragraphs. The first frame already shows something interesting.
4. **Naive versus right, side by side.** Where a demo compares a bad and a good version, the bad one is orange and the good one
   is teal, and both are visible at once.
5. **Same control, same pixels.** A chip, a slider, a panel looks identical in every demo. Use `common/`, do not redraw.

## Canvas

* **960 x 540** logical pixels, 16:9. Window flag `SDL_WINDOW_HIGH_PIXEL_DENSITY`, logical presentation
  `gd::kLogicalPresentation`, `SDL_ConvertEventToRenderCoordinates` first in `SDL_AppEvent` (see `adding-a-demo.md`).
* Fixed layout, nothing reflows. Coordinates are literal numbers or `constexpr` at the top of `main.cpp`.
* Screenshot `thumb.png` is the canvas at 1280 x 720 and doubles as the cover of the blog post.

## Color

Defined in `common/hud.hpp`, never type the RGB values again.

| Name | RGB | Meaning |
|---|---|---|
| `kTeal` | 13 148 136 | the good/right side, selected state, primary accent, title bar |
| `kTealDark` | 15 118 110 | teal text or edge on a light fill |
| `kTealSoft` | 204 251 241 | hover, highlighted row, "settled/ok" tint |
| `kOrange` | 234 88 12 | the naive/problem side, warning, the thing that goes wrong |
| `kInk` | 17 24 39 | text, edges, lines |
| `kMuted` | 107 114 128 | secondary text, disabled, axis labels |
| `kPaper` | 250 250 249 | background, disabled fill |
| `kGrid` | 231 229 228 | background grid, empty track, quiet fill |
| `kWhite` | 255 255 255 | panels, chip fill, knob |

Rules:

* **Teal = good, selected, on. Orange = naive, bad, warning.** Never swap it, never use orange as a neutral accent. If a demo
  has two series that are not good-versus-bad, use teal and ink.
* Data that needs more colors (terrain biomes, planets, a heat map) defines them as named `constexpr gd::Color` next to the
  code that uses them (`kSky`, `kBlue`, `kInkSoft`). UI chrome (chips, sliders, panels, title bar) uses only the table above.
* Overlays use the same hue with alpha (`gd::Color{17, 24, 39, 60}`), not a new gray.
* Text on teal or orange is `kWhite`. Text on `kTealSoft`, `kWhite`, `kPaper` is `kInk` (or `kMuted` for secondary).

## Type

One font: JetBrains Mono, the same as malura.de, drawn from bitmap atlases by `gd::Hud`. Three styles:

| Style | Cell | Use |
|---|---|---|
| `Regular` | 10 x 22 px | values, descriptions, hints, table cells |
| `Bold` | 10 x 22 px | labels, chip text, panel headings, the key figure of a line |
| `Large` | 19 x 43 px | the one big figure of a demo (the result, the rule number) |

* Monospaced means widths are exact: `hud.width(text, style)` is `characters * cell width`. Align columns by character count.
* Charset is ASCII plus `ä ö ü Ä Ö Ü ß ° · × ± … § €`, anything else is skipped silently. No emoji, no arrows, no box drawing.
* **Text on screen is English**, short, labels not sentences, sentence case, no trailing period. German lives in `demo.json`
  and the post.
* Numbers: fixed decimals per quantity (`%.1f`), thousands separators built by hand (a locale-dependent `snprintf` prints dots
  or commas depending on the machine), units after a space (`12 ms`, `60 fps`, `0.57 ms`). Percent without a space (`93%`).
* No em-dash (U+2014) anywhere on screen or in code.

## Page chrome

* **Background:** `gd::backdrop(r, 960, 540)` first in every frame: paper with a 30 px grid. Never draw a solid fill over the
  whole canvas unless the demo is a renderer showing its own picture (raytracer, shader), then keep the title bar.
* **Title bar:** `hud.titleBar(r, 960, "[ NAME ]", "short right text")`, 30 px teal strip. Title in square brackets,
  UPPERCASE, the demo name in English. The right text is one short phrase saying what is on screen right now (it may change
  with the mode, for example "lowest entropy first" or "tripod: one group of three in the air").
* **Margins:** content keeps 16 to 24 px from the left and right edge. The area between the title bar (y 30) and the control
  row is the stage.
* **Control row:** chips sit in one or more rows at the bottom, the first row at y = 476 (height 34, bottom edge 510) in most
  demos, left edge x = 40 or 24. Demos with more rows move the first row up (boids: three rows, 36 px apart). A side panel (sliders,
  readout) sits at the right, 16 px from the edge, below the title bar.
* **Hint line:** if keys or mouse actions are not obvious, one muted line of `Regular` text above the chips, for example
  `mouse = goal   ring = step threshold`. Name the keys the same way as on the chips.

## Components

### Card and panel

`gd::card(r, x, y, w, h, fill, edge)`: fill, 1 px edge, and a 4 px hard shadow down and to the right (ink at 16 percent).
A **panel** is a white card with `kInk` edge. Inner padding is 12 px, text lines are 22 to 24 px apart, first line `Bold`,
values `Regular`. A panel that shows a verdict colors only the one value (teal good, orange bad), not the whole panel.
A highlighted result panel may use `kTealSoft` (good) or a soft orange tint (bad) as fill.

### Chip (button)

Code: `common/ui.hpp`. One component for buttons, toggles and mode switches.

* White card, ink edge, `Bold` label centered. Height 34 px by default (28, 30, 32 exist in dense demos), padding 24 px left
  and right of the label, 8 px between chips in a group, 16 to 24 px between groups.
* **Selected** (mode is active, toggle is on): teal fill, white label. **Hover**: `kTealSoft` fill. **Disabled**: paper fill,
  muted edge and label, no hover. A chip that only fires an action (Reset, New seed) is never "selected".
* Label format: `<key> <Name>`, the key first so the shortcut is learnt from the screen: `G Grid search`, `1 Hand-set rings`,
  `Space Pause`, `R Reset`. Mode chips that exclude each other sit together and are numbered `1 2 3`.
* Standard keys: `Space` pause/resume, `N` single step, `R` reset or new seed, `1` to `9` modes or presets, `,` `.` scrub.
  Every chip has a key, every key is on a chip.
* A chip whose naive/problem state is on may be orange instead of teal (the demo then shows the bad version). Say so in the
  demo's hint, never use it for a plain toggle. In code: `{.on = naive, .fill = gd::kOrange}`. `ChipState` also has `.edge`
  and `.ink` overrides; use them only for this case, not to invent a new chip look.
* Layout: `gd::ui::ChipRow` places chips (`add` = label width + padding, `gap` = extra space, `newRow`, `x()` = cursor for a
  label between chips). Hit-test with `gd::ui::inside`.

### Slider

Code: `gd::ui::drawSlider(r, x, cy, w, t, {.held, .dimmed, .heldFill})` in `common/ui.hpp`, hit area `gd::ui::sliderHit`.
The mapping from value to fraction `t` stays in the demo's `logic.hpp`.

* Label `Bold` left, value `Regular` right of the track. Track 4 px high: `kGrid` fill, `kMuted` outline, teal fill up to the
  value. Knob 14 x 24 white card, teal while dragged (orange only where the slider steers the naive side, `.heldFill`).
* Marks on the track (a default value, a threshold) are drawn after the slider and left out where the knob covers them.
* Value snaps to a sensible step (0.1, 0.01, 1) and the shown decimals match the step. A slider that is irrelevant in the
  current mode is dimmed (`kMuted` label, no teal fill), not hidden.
* The drag ends on mouse button up even outside the window and when the window loses focus.

### Plots, bars and histograms

* Plot area is a white card with ink edge, grid lines `kGrid`, axis labels `kMuted` `Regular`, the curve in teal (good) or
  orange (naive), the current value marked with a filled disc (`bid-rent-town` adds dashed guides).
* Bars: teal by default, orange for the one that is the point (the naive result, the outlier), `kGrid` for empty. Axis
  numbers below.
* Show the measured number next to the picture (`unsupported 0%`, `contradictions 2`). A picture without a number is half a
  demo.

## Behavior

* Everything is clickable or key-driven, nothing needs a menu. The mouse maps through `SDL_ConvertEventToRenderCoordinates`.
* Toggle keys ignore key repeat (`!event->key.repeat`), drags reset on button up, focus loss and mode change. The full
  review list is `.claude/rules/gamedev-cpp.md` in the malura repo.
* State that the demo derives from its settings (counts, success rates) is reset when the settings change, so the screen
  never shows a number for a setup that is gone.
* Animation is framerate independent (fixed step with accumulator, `dt` clamped).
* Native `--frames N` exits 0, `SDL_APP_FAILURE` on any SDL error with a log line.

## Check your demo against this

1. Screenshot the canvas at 1280 x 720 (`adding-a-demo.md`), look at it next to two other demos. Does the control row, the
   title bar, the panel look like theirs?
2. Colors: only the table above in the UI, teal good, orange naive.
3. Chips: from `ui.hpp`, label `<key> <Name>`, selected = teal.
4. Text: English, short, `Regular` for values, `Bold` for labels, no stray fonts.
5. First frame shows something without input; every key is on a chip.
6. `thumb.png` is the cover, so it must read well small: one clear idea, the title bar visible, no empty half.

## Known differences in old demos

Chips and sliders of nearly all demos come from `common/ui.hpp` and `common/ui_gl.hpp` (moved over 2026-11-07, checked with
`scripts/regress.sh`). Left as they were on purpose: `hex-koordinaten` and `hex-wraparound` (text offset in half pixels),
`input-buffer` (label 2 px lower), `rule-30-random` (left-aligned label, other disabled fill), `gamma-linear` (a scrub marker,
not a slider). Do not copy those variants into a new demo.
