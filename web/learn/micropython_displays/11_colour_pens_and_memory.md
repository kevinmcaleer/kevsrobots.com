---
layout: lesson
title: Colour, Pens and Memory
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/11_colour_pens_and_memory.jpg
date: 2026-12-09
previous: 10_meet_picographics.html
next: 12_picographics_on_other_screens.html
description: PicoGraphics pen types from 1-bit to RGB888, what each costs in RAM,
  why RGB332 bands blues and greys, palettes, HSV rainbows, fonts after v1.29 and
  clipping
percent: 72
duration: 9
quiz_total: 48
date_updated: 2026-12-09
navigation:
- name: MicroPython Displays - OLEDs, SPI Screens and PicoGraphics
- content:
  - section: Introduction
    content:
    - name: MicroPython Displays - OLEDs, SPI Screens and PicoGraphics
      link: 00_intro.html
  - section: How screens work
    content:
    - name: How Small Displays Work
      link: 01_how_small_displays_work.html
    - name: I2C or SPI for a Screen?
      link: 02_i2c_or_spi_for_a_screen.html
  - section: Mono OLEDs with framebuf
    content:
    - name: Wiring an SSD1306
      link: 03_wiring_an_ssd1306.html
    - name: Drawing with framebuf
      link: 04_drawing_with_framebuf.html
    - name: Icons and Bitmaps
      link: 05_icons_and_bitmaps.html
    - name: Animation and Speed
      link: 06_animation_and_speed.html
    - name: The SH1106 Trap
      link: 07_the_sh1106_trap.html
  - section: SPI and the mono Robot Dash
    content:
    - name: SPI OLEDs
      link: 08_spi_oleds.html
    - name: 'Project: Robot Dash on a Mono OLED'
      link: 09_project_robot_dash_mono.html
  - section: Colour with PicoGraphics
    content:
    - name: Meet PicoGraphics
      link: 10_meet_picographics.html
    - name: Colour, Pens and Memory
      link: 11_colour_pens_and_memory.html
    - name: PicoGraphics on Other Screens
      link: 12_picographics_on_other_screens.html
    - name: 'Project: Robot Dash in Colour'
      link: 13_project_robot_dash_colour.html
  - section: Summary
    content:
    - name: Summary and What's Next
      link: 14_summary.html
---


![Course Cover Image]({{page.cover}}){:class="cover"}

---

By the end of this lesson you will be able to choose a PicoGraphics pen type by weighing colours against RAM, predict how a colour will look in RGB332 or RGB565, use palettes and HSV pens, and pick a font that works on current firmware.

---

## Pen types

When you create a PicoGraphics display you can choose its **pen type**: how many bits each pixel gets in the framebuffer. From Pimoroni's documentation:

| Pen type | Colours | Bits per pixel | Used for |
|---|---|---|---|
| `PEN_1BIT` | Black and white, with 16 dithered shades (0 to 15) | 1 | Mono OLEDs and Inky e-ink |
| `PEN_3BIT` | 8 colours | 3 | Inky Frame |
| `PEN_P4` | A palette of 16 colours you choose | 4 | Saving RAM when you only need a few colours |
| `PEN_P8` | A palette of 256 colours you choose | 8 | More colours, still cheap |
| `PEN_RGB332` | 256 fixed colours: 3 bits red, 3 green, 2 blue | 8 | **The default** for colour LCDs |
| `PEN_RGB565` | 65,536 colours: 5 bits red, 6 green, 5 blue | 16 | Smooth gradients and photos |
| `PEN_RGB888` | 16.7 million colours | 24 | Lots of RAM: big screens rarely fit |
{:class="table table-single"}

You choose it when you make the display:

```python
from picographics import PicoGraphics, DISPLAY_PICO_DISPLAY, PEN_RGB565

display = PicoGraphics(display=DISPLAY_PICO_DISPLAY, pen_type=PEN_RGB565, rotate=0)
```

---

## What each one costs

The framebuffer is width x height x bits per pixel / 8, just as in lesson 1:

| Pen type | Pico Display Pack, 240x135 | Display Pack 2.0 or 2.8, 320x240 |
|---|---|---|
| `PEN_P4` | 16,200 bytes | 38,400 bytes |
| `PEN_RGB332` | 32,400 bytes | 76,800 bytes |
| `PEN_RGB565` | 64,800 bytes | 153,600 bytes |
{:class="table table-single"}

```mermaid
flowchart LR
    A["P4: 16 colours, 16 KB"] --> B["RGB332: 256 colours, 32 KB"]
    B --> C["RGB565: 65,536 colours, 64 KB"]
    C --> D["Smoother colour, less free RAM"]
```

On a 240x135 Pack even RGB565 is fine on a Pico. On a 320x240 screen, RGB565 takes 150 KB, and Pimoroni's own README warns MicroPython only has about 192 KB to play with on an RP2040. That leaves very little for your program, so RGB332 or a palette is the usual choice there, or a Pico 2 with its 520 KB.

---

## How colours change

Fewer bits means fewer shades. The pen you create is rounded to the nearest colour the pen type can store. Pick a colour below and see what RGB565 and RGB332 turn it into:

{% include pen_colours.html %}

Try a pale sky blue, then a mid grey. Here's the same idea as Python you can run, using simple bit-chopping (PicoGraphics' exact rounding may differ by a step):

{% capture snakie_code %}# What happens to a colour in RGB565 and RGB332? (pure Python, no screen needed)

def to_rgb565(r, g, b):
    return (r >> 3, g >> 2, b >> 3)          # keep 5 bits red, 6 green, 5 blue


def from_rgb565(r5, g6, b5):
    return (r5 * 255 // 31, g6 * 255 // 63, b5 * 255 // 31)


def to_rgb332(r, g, b):
    return (r >> 5, g >> 5, b >> 6)          # keep 3 bits red, 3 green, 2 blue


def from_rgb332(r3, g3, b2):
    return (r3 * 255 // 7, g3 * 255 // 7, b2 * 255 // 3)


for name, colour in (("sky blue", (135, 206, 235)), ("grey", (100, 100, 100)),
                     ("navy", (0, 0, 128)), ("orange", (255, 165, 0))):
    print(name, colour)
    print("   RGB565 shows", from_rgb565(*to_rgb565(*colour)))
    print("   RGB332 shows", from_rgb332(*to_rgb332(*colour)))

print()
print("Every blue RGB332 can show:", sorted(set(from_rgb332(0, 0, b >> 6)[2] for b in range(256))))
{% endcapture %}
{% include snakie.html code=snakie_code name="pen_rounding.py" view="code" %}

That last line is the insight. **RGB332 has only 4 levels of blue**: 0, 85, 170 and 255. Red and green get 8 each. So:

- Subtle blues jump in big steps, and a sky gradient shows clear **bands**.
- Greys go wrong too: mid grey (100, 100, 100) comes back as (109, 109, 85), slightly yellow, because blue can't land on the same level as red and green.

If your design is all blues and greys and you have the RAM, use **RGB565**. If you only need a handful of colours, a **palette** (P4 or P8) is cheaper still and gives you exactly the colours you ask for.

Treat the number `create_pen()` gives you as a handle: pass it to `set_pen()` and don't do maths on it. Its format depends on the pen type.

---

## Palettes and HSV

In `PEN_P4` and `PEN_P8` modes, `create_pen(r, g, b)` uses up one palette slot. P4 has 16 slots, and asking for a 17th raises an error. Make your pens once at the start of the program, never inside the loop. You can also manage the palette directly with `set_palette([(r, g, b), ...])` and change a slot with `update_pen(index, r, g, b)`.

`create_pen_hsv(h, s, v)` makes a pen from hue, saturation and value, each from 0.0 to 1.0. Hue goes round the colour wheel, so stepping it makes rainbows. This program draws one in RGB565, where the gradient stays smooth:

```python
from picographics import PicoGraphics, DISPLAY_PICO_DISPLAY, PEN_RGB565

display = PicoGraphics(display=DISPLAY_PICO_DISPLAY, pen_type=PEN_RGB565, rotate=0)
display.set_backlight(0.5)
WIDTH, HEIGHT = display.get_bounds()

for x in range(WIDTH):
    display.set_pen(display.create_pen_hsv(x / WIDTH, 1.0, 1.0))   # hue 0.0 to 1.0
    display.line(x, 0, x, HEIGHT)

display.update()
```

Change `PEN_RGB565` to `PEN_RGB332` and run it again to see the bands appear.

---

## Fonts after firmware v1.29

PicoGraphics has three **bitmap fonts** built in, each named for its height in pixels:

- `bitmap6`
- `bitmap8`
- `bitmap14_outline`

Choose one with `display.set_font("bitmap8")` and make it bigger with the `scale` argument of `text()`.

Older tutorials, including some of my older videos, use the **Hershey vector fonts**: `sans`, `gothic`, `cursive`, `serif_italic` and `serif`. Since Pimoroni's MicroPython **v1.29.0** (August 2026) they're no longer in the firmware, and `display.set_font("sans")` raises `ValueError`. Use the bitmap fonts, or for smooth scalable text use Pimoroni's **PicoVector** library with an `.af` font file. `set_thickness()` only ever affected the vector fonts, so it now does nothing.

---

## Clipping

`set_clip(x, y, w, h)` limits drawing to a rectangle: anything outside it is ignored. `remove_clip()` lifts the limit. It's handy for a gauge or a scrolling area, where you can clear and redraw one box without any risk of spilling onto the rest of the screen:

```python
display.set_clip(0, 40, 240, 40)      # only rows 40 to 79 can change
display.set_pen(BLACK)
display.clear()                       # clears just the clip area
display.remove_clip()
```
{: .no-snakie }

---

## Robot Dash progress

The colour Robot Dash needs a background, white, black, and green, amber and red for the distance gauge: under 16 colours. So we could use `PEN_P4` and save RAM. We'll use the default `PEN_RGB332` instead, because it's simplest to read, fits easily on a 240x135 Pack, and our bold colours don't band. Its text will use `bitmap8`.

---

## Try it Yourself

1. Run the rainbow in RGB565 and RGB332 and count the bands you can see in the blue part.
2. In the pen widget, find a colour that comes out exactly the same in both RGB565 and RGB332.
3. Make a P4 display and create 17 pens in a loop. What error do you get, and on which pen?
4. **Challenge:** draw a "sky" gradient from dark blue at the top to pale blue at the bottom in RGB332, then pick four palette colours in P4 that look better.

---

## Common Issues

**Problem**: `ValueError` from `set_font("sans")` (or `serif`, `gothic`...).
**Solution**: Use `bitmap6`, `bitmap8` or `bitmap14_outline`, or PicoVector with an `.af` font.
**Why**: The Hershey vector fonts were removed from Pimoroni's MicroPython firmware in v1.29.0.

**Problem**: `MemoryError` when creating the display.
**Solution**: Use a smaller pen type (`PEN_RGB332` or `PEN_P4`), or create the display first, before loading anything big.
**Why**: The framebuffer needs one big block of free RAM.

**Problem**: Greys look slightly yellow, or gradients show stripes.
**Solution**: Use `PEN_RGB565` if you have the RAM, or a palette with the exact colours you want.
**Why**: RGB332 has only 4 levels of blue, so blues band and greys pick up a tint.

**Problem**: In P4 mode the program stops with an error after it's been running a while.
**Solution**: Create pens once, before the loop.
**Why**: Each `create_pen()` takes a palette slot, and there are only 16.

---

## Check your understanding

{% quiz %}
? How many bytes does a 240x135 framebuffer take in RGB565?
- [ ] 32,400
- [x] 64,800
- [ ] 97,200
> 240 x 135 pixels at 2 bytes each is 64,800 bytes.

? Why do blues band in RGB332?
- [ ] The screen can't show blue
- [x] Blue gets only 2 bits, so there are just 4 levels
- [ ] RGB332 is for mono screens
> Red and green get 3 bits (8 levels), blue only 2 bits (4 levels).

? An old tutorial calls `display.set_font("sans")` and it raises ValueError. Why?
- [ ] The text is too long
- [x] The Hershey vector fonts were removed from the firmware in v1.29.0
- [ ] It needs set_thickness() first
> Use a bitmap font such as bitmap8, or PicoVector with an .af font.

? In P4 mode, what happens when you create a 17th pen?
- [ ] It reuses pen 0
- [x] It raises an error because the palette is full
- [ ] It switches to RGB565
> P4 has 16 palette slots, and each create_pen() uses one.
{% endquiz %}
