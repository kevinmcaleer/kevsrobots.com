---
layout: lesson
title: Meet PicoGraphics
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/10_meet_picographics.jpg
date: 2026-12-09
previous: 09_project_robot_dash_mono.html
next: 11_colour_pens_and_memory.html
description: Install Pimoroni's MicroPython firmware, set up a Pico Display Pack with
  PicoGraphics, and draw with pens, text, shapes, buttons and the RGB LED
percent: 66
duration: 8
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

By the end of this lesson you will be able to install Pimoroni's MicroPython firmware, draw coloured text and shapes on a Pico Display Pack with PicoGraphics, and read its buttons and drive its RGB LED.

---

{% include youtubeplayer.html id="oqUUc-mqdak" %}

In this video I show how to draw graphics with MicroPython and PicoGraphics. This lesson covers the same ground step by step, with the details checked against Pimoroni's current documentation.

---

## What is PicoGraphics?

**PicoGraphics** is Pimoroni's display library. Where framebuf gives you one mono or simple colour buffer and leaves the screen to a separate driver, PicoGraphics bundles the drawing code **and** the screen drivers for dozens of displays into one module, written in C++ for speed.

It isn't a file you copy over, and it's not on PyPI or installable with `mip`. It's built into **Pimoroni's own MicroPython firmware**, so the first step is to put that firmware on your Pico.

---

## Install Pimoroni's firmware

1. Go to the releases page: [github.com/pimoroni/pimoroni-pico/releases](https://github.com/pimoroni/pimoroni-pico/releases)
2. Under the latest release (v1.29.0-2 when this course was written in December 2026), open **Assets** and download the `.uf2` file for your board. The files are named `<board>-<version>-pimoroni-micropython.uf2`, where `<board>` is `pico`, `picow`, `pico2` or `pico2_w`
3. Unplug the Pico, **hold down the BOOTSEL button**, and plug it back in. It appears on your computer as a drive called **RPI-RP2** (or **RP2350** on a Pico 2)
4. Drag the `.uf2` file onto that drive. The Pico reboots running Pimoroni's MicroPython

Pick the file that matches your board exactly: a `pico` build won't run on a Pico 2, and a `pico` build on a Pico W has no Wi-Fi. Pimoroni's firmware is still MicroPython, so everything from lessons 1 to 9 keeps working, including `framebuf` and `ssd1306.py`.

> **Teachers**: copy any programs off shared Picos before changing firmware, as a firmware change can leave you with an empty filesystem. Pico Display Packs cost noticeably more than a mono OLED, so for a large class one Pack per pair, or one on a visualiser, works well. They also have a bright backlit screen: keep the backlight at half or below for close-up work.

---

## Fit the Display Pack

The **Pico Display Pack** is a 1.14 inch, 240x135 pixel IPS LCD with an ST7789 driver chip, four buttons (A, B, X, Y) and an RGB LED. It plugs straight onto a Pico with male headers soldered on: check which way round it goes on Pimoroni's product page first, then push it on evenly. These are the pins it uses:

| Pack part | Pico pins |
|---|---|
| LCD (SPI) | GP16 DC, GP17 CS, GP18 SCK, GP19 MOSI |
| Backlight | GP20 |
| Buttons A, B, X, Y | GP12, GP13, GP14, GP15 |
| RGB LED (red, green, blue) | GP6, GP7, GP8 |
{:class="table table-single"}

GP26 isn't used by the Pack, so the Robot Dash potentiometer can stay where it is. GP12 to GP14 are taken by the buttons, so the SPI OLED from lesson 8 can't be used at the same time.

---

## Hello, colour

Save this as `hello_colour.py` and run it:

```python
from picographics import PicoGraphics, DISPLAY_PICO_DISPLAY

display = PicoGraphics(display=DISPLAY_PICO_DISPLAY, rotate=0)
display.set_backlight(0.5)                 # 0.0 (off) to 1.0 (full)
WIDTH, HEIGHT = display.get_bounds()       # 240, 135

BLACK = display.create_pen(0, 0, 0)
WHITE = display.create_pen(255, 255, 255)
CYAN = display.create_pen(0, 200, 255)

display.set_pen(BLACK)
display.clear()                            # clear() fills with the CURRENT pen

display.set_pen(CYAN)
display.rectangle(0, 0, WIDTH, 30)         # a title bar

display.set_font("bitmap8")
display.set_pen(BLACK)
display.text("Robot Dash", 10, 7, WIDTH, 2)
display.set_pen(WHITE)
display.text("Hello in colour!", 10, 50, WIDTH, 3)

display.update()                           # send the buffer to the screen
```

Four ideas are new compared with framebuf:

- **Pens.** Instead of a colour number on every call, you make a pen with `create_pen(r, g, b)` (0 to 255 each), choose it with `set_pen()`, and every drawing call after that uses it.
- **`clear()` uses the current pen.** It doesn't mean "black". If you just drew something white, `clear()` gives you a white screen. Always `set_pen(BLACK)` first.
- **`text(text, x, y, wordwrap, scale)`.** `wordwrap` is how many pixels wide the text may go before it wraps, and `scale` makes it bigger. So `display.text("Hello", 10, 10, 240, 3)` draws three-times-size text that wraps at 240 pixels.
- **`update()`, not `show()`.** Same job: send the framebuffer to the screen.

```mermaid
flowchart LR
    A["create_pen(r, g, b)"] --> B["set_pen(pen)"]
    B --> C["clear, rectangle, circle, text..."]
    C --> D["update()"]
    D --> E["ST7789 LCD over SPI"]
```

---

## Shapes and measuring text

| framebuf (lessons 4 to 9) | PicoGraphics | Notes |
|---|---|---|
| `fill(0)` | `set_pen(BLACK)` then `clear()` | Fills with the current pen |
| `fill_rect(x, y, w, h, c)` | `rectangle(x, y, w, h)` | Always solid |
| `ellipse(x, y, r, r, c, True)` | `circle(x, y, r)` | Solid circle |
| `line(x1, y1, x2, y2, c)` | `line(x1, y1, x2, y2)` or with a 5th `thickness` | Thick lines are built in |
| `poly(...)` | `triangle(x1, y1, x2, y2, x3, y3)` or `polygon([(x, y), ...])` | A list of tuples, not an array |
| `pixel(x, y, c)` / `hline` | `pixel(x, y)` / `pixel_span(x, y, length)` | |
| `show()` | `update()` | |
{:class="table table-single"}

`measure_text(text, scale)` tells you how wide some text will be in pixels, which makes centring easy. This snippet goes after the setup in `hello_colour.py`:

```python
label = "READY"
width = display.measure_text(label, 4)
display.text(label, (WIDTH - width) // 2, 90, WIDTH, 4)   # centred across the screen
display.update()
```
{: .no-snakie }

---

## Buttons and the RGB LED

The buttons are ordinary pins with pull-ups, so a pressed button reads **0**. The RGB LED is driven with Pimoroni's `RGBLED` class from the `pimoroni` module, which is also in the firmware. Save this as `buttons.py`:

```python
import time
from machine import Pin
from picographics import PicoGraphics, DISPLAY_PICO_DISPLAY
from pimoroni import RGBLED

display = PicoGraphics(display=DISPLAY_PICO_DISPLAY, rotate=0)
display.set_backlight(0.5)
display.set_font("bitmap8")
led = RGBLED(6, 7, 8)                      # the Display Pack 2.8" uses 26, 27, 28

button_a = Pin(12, Pin.IN, Pin.PULL_UP)
button_b = Pin(13, Pin.IN, Pin.PULL_UP)
button_x = Pin(14, Pin.IN, Pin.PULL_UP)
button_y = Pin(15, Pin.IN, Pin.PULL_UP)

BLACK = display.create_pen(0, 0, 0)
WHITE = display.create_pen(255, 255, 255)

while True:
    if button_a.value() == 0:              # pressed reads 0 (pull-up)
        message, colour = "A: red", (255, 0, 0)
    elif button_b.value() == 0:
        message, colour = "B: green", (0, 255, 0)
    elif button_x.value() == 0:
        message, colour = "X: blue", (0, 0, 255)
    elif button_y.value() == 0:
        message, colour = "Y: off", (0, 0, 0)
    else:
        message, colour = None, None

    if message:
        led.set_rgb(*colour)
        display.set_pen(BLACK)
        display.clear()
        display.set_pen(WHITE)
        display.text(message, 10, 50, 240, 4)
        display.update()

    time.sleep(0.05)
```

Press each button and the LED and screen change together.

---

## Robot Dash progress

We can now draw in colour, read four buttons and light an LED. That's everything the colour Robot Dash needs. Before we build it, lesson 11 looks at what colour costs in memory, because it decides which pen type the project will use.

---

## Try it Yourself

1. Change the title bar colour and the backlight level. What's the lowest backlight you can comfortably read?
2. Draw the Robot Dash face from lesson 4 with `circle()`: white eyes, black pupils.
3. Use `measure_text()` to centre "Robot Dash" in the title bar at scale 2.
4. **Challenge:** make button X cycle the backlight through 0.25, 0.5, 0.75 and 1.0.

---

## Common Issues

**Problem**: `ImportError: no module named 'picographics'`.
**Solution**: Flash Pimoroni's MicroPython firmware for your exact board, as above.
**Why**: PicoGraphics is built into Pimoroni's firmware. Stock MicroPython doesn't have it, and it can't be installed with mip.

**Problem**: The whole screen goes white (or another colour) when you clear it.
**Solution**: `display.set_pen(BLACK)` before `display.clear()`.
**Why**: `clear()` fills the screen with whichever pen is current.

**Problem**: You drew everything and the screen is still blank or unchanged.
**Solution**: Call `display.update()` after drawing, and check `set_backlight()` isn't 0.
**Why**: Drawing only changes the buffer, and a backlight at 0 shows nothing at all.

**Problem**: The text is tiny.
**Solution**: Pass a bigger `scale`, for example `display.text("Hi", 10, 10, 240, 4)`.
**Why**: The bitmap fonts are only 6 to 14 pixels tall at scale 1, which is small on a sharp 1.14 inch screen.

---

## Check your understanding

{% quiz %}
? How do you get PicoGraphics onto a Pico?
- [ ] `mip.install("picographics")`
- [ ] Copy `picographics.py` with Thonny
- [x] Flash Pimoroni's MicroPython firmware, which has it built in
> PicoGraphics is compiled into Pimoroni's firmware builds.

? What colour does `display.clear()` fill the screen with?
- [ ] Always black
- [x] Whatever pen is currently set
- [ ] Always white
> Set the background pen first, then clear.

? A Display Pack button is pressed. What does `button_a.value()` return?
- [x] 0
- [ ] 1
- [ ] True
> The buttons use pull-ups: released reads 1, pressed connects the pin to ground and reads 0.

? Which call sends the PicoGraphics buffer to the screen?
- [ ] show()
- [x] update()
- [ ] flush()
> It does the same job as framebuf drivers' show().
{% endquiz %}
