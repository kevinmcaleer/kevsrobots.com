---
layout: lesson
title: The SH1106 Trap
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/07_the_sh1106_trap.jpg
date: 2026-12-09
previous: 06_animation_and_speed.html
next: 08_spi_oleds.html
description: Why 1.3 inch OLEDs sold as SSD1306 compatible show a stripe of noise,
  how to drive the SH1106 properly, and two driver quirks that make shapes vanish
percent: 48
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

By the end of this lesson you will be able to tell an SH1106 OLED from an SSD1306, drive it with the right driver, and work round the two quirks that make shapes disappear.

---

## The bigger screen that doesn't work

You've got Robot Dash running on a 0.96 inch OLED, so you buy a 1.3 inch one: same 128x64 pixels, same four pins, and the listing says "SSD1306 compatible". You plug it in, run the same code, and get the picture shifted sideways with a stripe of random dots down one edge. Some modules show something even more garbled.

That's not a wiring fault. Most 1.3 inch 128x64 OLEDs use a different driver chip, the **SH1106**, whatever the listing says. It speaks almost the same I2C commands, which is why the shops call it compatible, but it differs in two ways that matter:

- **Its memory is 132 columns wide, not 128.** The glass shows 128 of them, starting at column 2. Send 128 columns starting at column 0, as the SSD1306 driver does, and everything lands two pixels to the left, while the right-hand edge shows columns nobody wrote to, full of whatever random data was there at power-up.
- **It has no "horizontal addressing mode".** The SSD1306 driver sends the whole 1 KB frame in one go and trusts the chip to wrap to the next page. The SH1106 can't, so it has to be sent one 8-pixel-high page at a time.

```mermaid
flowchart LR
    A["Your 128 columns"] --> B["SSD1306 driver: starts at column 0, one long write"]
    B --> C["SH1106 RAM, 132 columns"]
    C --> D["Glass shows columns 2 to 129: shifted picture and a noisy stripe"]
    A --> E["SH1106 driver: starts at column 2, page by page"]
    E --> C
```

---

## Which chip have I got?

You can't tell by the I2C address: both chips usually answer at 0x3C. Go by the size, and the seller's datasheet if there is one.

| Screen | Pixels | Usual chip | Driver |
|---|---|---|---|
| 0.91 inch | 128x32 | SSD1306 | `ssd1306` |
| 0.96 inch | 128x64 | SSD1306 | `ssd1306` |
| 1.3 inch | 128x64 | **SH1106** | `sh1106` |
| 1.12 inch, such as Pimoroni's mono OLED breakout | 128x128 | SH1107 | PicoGraphics, see lesson 12 |
{:class="table table-single"}

"Usual" is doing a lot of work in that table. If a 0.96 inch screen shows the noisy stripe, it's an SH1106 too.

---

## Install the SH1106 driver

The SH1106 driver most people use is Robert Hammelrath's (robert-hh on GitHub). Install it any of these ways:

1. **mpremote**: `mpremote mip install github:robert-hh/SH1106`
2. **On a Pico W**, after connecting to Wi-Fi: `import mip` then `mip.install("github:robert-hh/SH1106")`
3. **By hand**: download `sh1106.py` from [github.com/robert-hh/SH1106](https://github.com/robert-hh/SH1106) and save it to the Pico with Thonny

We read the source to get its API right:

| Call | Does |
|---|---|
| `SH1106_I2C(width, height, i2c, res=None, addr=0x3c, rotate=0, external_vcc=False, delay=0)` | Makes the display. `rotate` can be 0, 90, 180 or 270 |
| `show()` | Sends only the 8-pixel pages you've drawn on since the last show |
| `show(full_update=True)` | Sends every page |
| `sleep(True)` / `sleep(False)` | Panel off and on |
| `flip()` | Turns the picture upside down |
| `contrast(n)`, `invert(1)` | As on the SSD1306 |
{:class="table table-single"}

The wiring is the same four pins as lesson 3: GND, VCC to 3V3, SCL to GP5, SDA to GP4. Check the pin order printed on your module, as 1.3 inch boards often put VCC and GND the other way round from the 0.96 inch ones.

> **Teachers**: if your class kit has a mix of 0.96 inch and 1.3 inch screens, label the 1.3 inch ones "SH1106" on the back before the lesson. Otherwise the learners with the bigger screens spend the lesson thinking they've wired it wrong.

---

## Two quirks that make shapes vanish

This driver saves time by only sending the pages you drew on. It keeps track by replacing framebuf's drawing methods with its own versions that note which rows changed: `pixel`, `text`, `line`, `hline`, `vline`, `fill`, `fill_rect`, `rect`, `ellipse`, `blit` and `scroll`. We ran it on MicroPython 1.26 and found two catches:

1. **`poly()` isn't tracked.** Draw a polygon, call `show()`, and nothing appears, because the driver doesn't know those pages changed.
2. **Its `rect()` and `ellipse()` take no fill argument.** `display.ellipse(64, 32, 10, 10, 1, True)` stops with `TypeError: ellipse() takes 7 positional arguments but 8 were given`, and `rect(..., 1, True)` does the same. The quadrant mask is missing too.

The quick fix for the first is `display.show(full_update=True)`, which sends every page whatever you drew. Calling framebuf's method directly, as `framebuf.FrameBuffer.ellipse(display, ...)`, doesn't work: MicroPython refuses with "argument should be a 'FrameBuffer'", because the display is a subclass.

The tidy fix is a small subclass that puts framebuf's full versions back and still tells the driver which pages changed. Save this as `robot_sh1106.py` on the Pico:

```python
"""SH1106_I2C with framebuf's full rect, ellipse and poly put back."""

from sh1106 import SH1106, SH1106_I2C


class RobotSH1106(SH1106_I2C):
    def rect(self, x, y, w, h, c, f=False):
        super(SH1106, self).rect(x, y, w, h, c, f)      # skip SH1106's version
        self.register_updates(y, y + h - 1)              # mark those pages as changed

    def ellipse(self, x, y, xr, yr, c, f=False, m=0b1111):
        super(SH1106, self).ellipse(x, y, xr, yr, c, f, m)
        self.register_updates(y - yr, y + yr)

    def poly(self, x, y, coords, c, f=False):
        super(SH1106, self).poly(x, y, coords, c, f)
        self.register_updates(0, self.height - 1)        # simplest: the whole screen
```

`super(SH1106, self)` means "start looking for the method **above** SH1106", which is framebuf itself. `register_updates()` is the driver's own method for marking rows as changed.

Now the Robot Dash face from lesson 4 runs unchanged. Save this as `face_sh1106.py`:

```python
from machine import Pin, I2C
from robot_sh1106 import RobotSH1106

i2c = I2C(0, scl=Pin(5), sda=Pin(4), freq=400_000)
display = RobotSH1106(128, 64, i2c)


def draw_eye(display, cx, cy, look):
    display.ellipse(cx, cy, 10, 8, 1, True)
    display.ellipse(cx + look, cy, 4, 4, 0, True)


def draw_face(display, look=0):
    draw_eye(display, 40, 16, look)
    draw_eye(display, 88, 16, look)
    display.ellipse(64, 28, 12, 6, 1, False, 0b1100)


display.fill(0)
draw_face(display, look=3)
display.show()
```

Only the import and the `display =` line differ from the SSD1306 version.

---

## Robot Dash progress

Robot Dash now runs on both common 128x64 OLEDs. The drawing functions didn't change at all: we fixed the driver to match framebuf, rather than rewriting our code to dodge the driver. That's the payoff of keeping the screen-specific bits at the top of the program.

---

## Try it Yourself

1. Run the lesson 4 face with the plain `SSD1306_I2C` driver on a 1.3 inch screen, if you have one. Draw a 1-pixel border with `rect(0, 0, 128, 64, 1)` and see which edge goes missing.
2. With the plain `SH1106_I2C`, draw a filled triangle with `poly()` and call `show()`. Then try `show(full_update=True)`.
3. Try `RobotSH1106(128, 64, i2c, rotate=180)` for a screen mounted upside down.
4. **Challenge:** time `show()` and `show(full_update=True)` with `ticks_us()` after changing only the eyes. How much does sending just the changed pages save?

---

## Common Issues

**Problem**: The picture is shifted by 2 pixels with a stripe of random dots down one edge.
**Solution**: It's an SH1106. Use the `sh1106` driver instead of `ssd1306`.
**Why**: The SH1106's memory is 132 columns wide and the visible part starts at column 2.

**Problem**: `TypeError: ellipse() takes 7 positional arguments but 8 were given`.
**Solution**: Use the `RobotSH1106` subclass above, or `fill_rect` for solid rectangles.
**Why**: The SH1106 driver's own `rect` and `ellipse` don't accept framebuf's fill argument.

**Problem**: A polygon (or anything else) doesn't appear after `show()`.
**Solution**: Call `show(full_update=True)`, or use `RobotSH1106`.
**Why**: The driver only sends pages it knows changed, and it doesn't track `poly()`.

**Problem**: The screen stays black, but `i2c.scan()` finds it.
**Solution**: Call `display.sleep(False)` and `display.show(full_update=True)`, then check the contrast isn't 0.
**Why**: Some modules need waking, and a show with nothing marked as changed sends nothing.

---

## Check your understanding

{% quiz %}
? Why does a 1.3 inch SH1106 screen show a noisy stripe with the SSD1306 driver?
- [ ] It needs 5 V
- [x] Its memory is 132 columns wide and the visible part starts at column 2
- [ ] It uses SPI, not I2C
> The SSD1306 driver writes from column 0, so the picture lands 2 pixels out and the columns at the edge are left showing random data.

? You draw a triangle with `poly()` on the robert-hh SH1106 driver and call `show()`. Nothing appears. Why?
- [ ] poly() doesn't exist on MicroPython
- [x] The driver only sends pages it knows changed, and poly() isn't tracked
- [ ] The triangle is off the screen
> show(full_update=True) sends every page, or a subclass can register the change.

? What does `super(SH1106, self).ellipse(...)` call?
- [ ] SH1106's own ellipse
- [x] framebuf's ellipse, the next one up above SH1106
- [ ] Nothing, it's an error
> super(SH1106, self) starts the search above SH1106, which is framebuf.FrameBuffer.
{% endquiz %}
