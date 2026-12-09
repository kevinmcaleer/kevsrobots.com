---
layout: lesson
title: PicoGraphics on Other Screens
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/12_picographics_on_other_screens.jpg
date: 2026-12-09
previous: 11_colour_pens_and_memory.html
next: 13_project_robot_dash_colour.html
description: The same PicoGraphics code on other displays, from round LCDs and e-ink
  to Unicorn LED matrices and a mono I2C OLED, with custom pins and portable code
percent: 78
duration: 7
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

By the end of this lesson you will be able to set PicoGraphics up for other Pimoroni displays, use custom SPI and I2C pins, and write drawing code that adapts to any screen size.

---

## One library, many screens

The big win with PicoGraphics is that the drawing calls are the same on every screen it supports. Change the `display=` constant and the same `rectangle()`, `text()` and `update()` work on a round LCD, an e-ink badge or an LED matrix. Here are the constants you're most likely to meet, from Pimoroni's documentation:

| Constant | Screen | Size |
|---|---|---|
| `DISPLAY_PICO_DISPLAY` | Pico Display Pack, 1.14 inch LCD | 240x135 |
| `DISPLAY_PICO_DISPLAY_2` | Pico Display Pack 2.0 and 2.8 inch | 320x240 |
| `DISPLAY_PICO_EXPLORER` | Pico Explorer Base | 240x240 |
| `DISPLAY_LCD_240X240` | Square SPI LCD breakout | 240x240 |
| `DISPLAY_ROUND_LCD_240X240` | Round SPI LCD breakout | 240x240 |
| `DISPLAY_LCD_160X80` | Small SPI LCD breakout | 160x80 |
| `DISPLAY_I2C_OLED_128X128` | 1.12 inch mono I2C OLED breakout (SH1107) | 128x128 |
| `DISPLAY_INKY_PACK` | Pico Inky Pack e-ink, also Badger 2040 | 296x128 |
| `DISPLAY_GFX_PACK` | Pico GFX Pack mono LCD | 128x64 |
| `DISPLAY_GALACTIC_UNICORN` | LED matrix | 53x11 |
| `DISPLAY_COSMIC_UNICORN` | LED matrix | 32x32 |
| `DISPLAY_STELLAR_UNICORN` | LED matrix | 16x16 |
| `DISPLAY_TUFTY_2040` | Tufty 2040 badge, parallel LCD | 320x240 |
{:class="table table-single"}

```mermaid
flowchart LR
    C["Your drawing code: get_bounds, set_pen, text, update"] --> P["PicoGraphics"]
    P --> L["SPI LCDs: Display Packs, round and square breakouts"]
    P --> E["E-ink: Inky Pack, Badger"]
    P --> O["Mono I2C OLED 128x128"]
    P --> U["LED matrices: the Unicorns"]
```

---

## Write it once: get_bounds()

The secret to code that works on all of them is never to type a screen size. Ask the display:

```python
from picographics import PicoGraphics, DISPLAY_PICO_DISPLAY

display = PicoGraphics(display=DISPLAY_PICO_DISPLAY, rotate=0)
WIDTH, HEIGHT = display.get_bounds()

BLACK = display.create_pen(0, 0, 0)
GREEN = display.create_pen(0, 255, 0)

display.set_pen(BLACK)
display.clear()
display.set_pen(GREEN)
display.rectangle(0, HEIGHT - 10, WIDTH, 10)                    # a bar along the bottom
display.circle(WIDTH // 2, HEIGHT // 2, min(WIDTH, HEIGHT) // 4) # a circle in the middle
display.update()
```

Change `DISPLAY_PICO_DISPLAY` (in both places) to `DISPLAY_PICO_DISPLAY_2` and the bar and circle still land in the right places on the bigger screen.

---

## Custom pins: SPIBus

The Packs and the Explorer have fixed pins that PicoGraphics already knows. A breakout on a breadboard can go on other pins, so you describe them with `SPIBus` from the `pimoroni_bus` module (also built into the firmware):

```python
from pimoroni_bus import SPIBus
from picographics import PicoGraphics, DISPLAY_LCD_240X240

spibus = SPIBus(cs=17, dc=16, sck=18, mosi=19)
display = PicoGraphics(display=DISPLAY_LCD_240X240, bus=spibus)
```

The numbers are GPIO numbers. Pick SCK and MOSI pins that belong to the same SPI bus, as in lesson 8.

---

## A mono OLED with PicoGraphics

Pimoroni's 1.12 inch 128x128 mono OLED uses an SH1107 chip, which `ssd1306.py` can't drive. PicoGraphics can. Wire it to the same I2C pins as before and describe them with `PimoroniI2C(sda, scl)`:

```python
from pimoroni_i2c import PimoroniI2C
from picographics import PicoGraphics, DISPLAY_I2C_OLED_128X128

i2c = PimoroniI2C(4, 5)                  # sda=GP4, scl=GP5: the same pins as lesson 3
display = PicoGraphics(display=DISPLAY_I2C_OLED_128X128, bus=i2c)

display.set_pen(0)                       # 0 is black
display.clear()
display.set_pen(15)                      # 15 is white
display.set_font("bitmap8")
display.text("Robot Dash", 4, 4, 128, 2)
display.update()
```

Mono screens use the 1-bit pen type, so there's no `create_pen()`. Instead `set_pen()` takes a shade from **0 (black) to 15 (white)**. The numbers in between are greys made by **dithering**, mixing black and white pixels in a pattern. Pimoroni advise against using them for text, thin lines or small details, which break up into dots. Keep greys for big filled areas.

---

## E-ink and LED matrices

**E-ink** (the Inky Pack and Badger 2040) works with the same calls, but `update()` takes a second or more and the screen may flash as it refreshes. Draw everything, then update once. The upside is that the picture stays with no power at all, which makes it great for name badges and labels, and poor for animation.

**The Unicorns** are LED matrices with their own module, and they're updated differently. You don't call `display.update()`; you pass the PicoGraphics buffer to the Unicorn object. The Unicorn boards now have their own firmware and examples, from [github.com/pimoroni/unicorn/releases](https://github.com/pimoroni/unicorn/releases/latest), which includes the `galactic` module and PicoGraphics:

```python
from galactic import GalacticUnicorn
from picographics import PicoGraphics, DISPLAY_GALACTIC_UNICORN

galactic_unicorn = GalacticUnicorn()
display = PicoGraphics(display=DISPLAY_GALACTIC_UNICORN)

display.set_pen(display.create_pen(255, 0, 0))
display.pixel(0, 0)
galactic_unicorn.update(display)         # not display.update()
```

53x11 pixels is tiny, so `get_bounds()` really earns its keep here. I made a rhythm game on the 53x11 Unicorn in [this video](https://www.youtube.com/watch?v=OBAn3GVU4v0), if you'd like to see what's possible.

> **Teachers**: the LED matrices and backlit LCDs are bright. Set the backlight or brightness low for close-up classroom work, and remind learners not to stare into a full-white matrix.

---

## Further watching: Presto

Pimoroni's **Presto** is a bigger touchscreen board that also uses PicoGraphics. I tried it out in this video:

{% include youtubeplayer.html id="9F3R4p2UXoo" %}

It sets up a little differently from the Packs, so follow Pimoroni's own Presto examples for the setup lines. Once it's running, the drawing calls from this course carry straight over.

---

## Robot Dash progress

The colour Robot Dash will use `get_bounds()` for every position, so it will run on a Pico Display Pack 2.0 or 2.8 by changing one constant (and the RGB LED pins on the 2.8). That's the PicoGraphics version of the "draw functions take a display" idea from lesson 4.

---

## Try it Yourself

1. Run the `get_bounds()` example with `rotate=90`. What do `WIDTH` and `HEIGHT` become?
2. If you have the mono OLED breakout, draw a big filled rectangle in shade 8, and some text in shade 8 next to it. Which looks better?
3. Write a `centre_text(display, text, y, scale)` function using `get_bounds()` and `measure_text()` that works on any screen.
4. **Challenge:** make a progress bar function that fills a given fraction of the screen width, and test it at two different screen sizes.

---

## Common Issues

**Problem**: `ImportError: no module named 'galactic'` (or `pimoroni_bus`, `pimoroni_i2c`).
**Solution**: Flash the Pimoroni firmware build for your board.
**Why**: These modules are part of Pimoroni's firmware, like PicoGraphics.

**Problem**: A Unicorn stays dark after `display.update()`.
**Solution**: Call `galactic_unicorn.update(display)` (or the Cosmic or Stellar equivalent) instead.
**Why**: The Unicorn boards drive their LEDs themselves and take the picture from the PicoGraphics buffer.

**Problem**: Grey text on the mono OLED looks broken and dotty.
**Solution**: Use pen 15 (white) or 0 (black) for text and thin lines.
**Why**: Greys 1 to 14 are made by dithering, which breaks up small details.

**Problem**: Shapes are in the wrong place on a different screen.
**Solution**: Replace fixed numbers like 240 and 135 with `WIDTH` and `HEIGHT` from `get_bounds()`.
**Why**: Every display has its own size, and rotation swaps width and height.

---

## Check your understanding

{% quiz %}
? How do you write PicoGraphics code that works on screens of different sizes?
- [ ] Use scale=1 everywhere
- [x] Read the size with get_bounds() and work positions out from WIDTH and HEIGHT
- [ ] Always use DISPLAY_PICO_DISPLAY
> get_bounds() returns the real width and height, including after rotation.

? On the mono 128x128 OLED, what does `set_pen(15)` choose?
- [ ] Pen number 15 from a palette
- [x] White
- [ ] A light grey
> In 1-bit mode pens are shades from 0 (black) to 15 (white), with dithered greys between.

? How do you show a PicoGraphics picture on a Unicorn LED matrix?
- [ ] display.update()
- [x] Pass the display to the Unicorn's own update(), for example galactic_unicorn.update(display)
- [ ] display.show()
> The Unicorn object drives the LEDs and reads the picture from the PicoGraphics buffer.
{% endquiz %}
