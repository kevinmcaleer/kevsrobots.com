---
layout: lesson
title: Drawing with framebuf
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/04_drawing_with_framebuf.jpg
date: 2026-12-09
previous: 03_wiring_an_ssd1306.html
next: 05_icons_and_bitmaps.html
description: Coordinates, every framebuf drawing method including ellipse quadrants
  and polygons, and the Robot Dash face drawn by a function that works on any screen
percent: 30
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

By the end of this lesson you will be able to draw lines, shapes, polygons and text with framebuf, and write a drawing function that works on any framebuf screen, real or simulated.

---

## Where is (0, 0)?

Screens count from the **top-left** corner. x goes right, from 0 to 127 on our OLED. y goes **down**, from 0 to 63. So (127, 63) is the bottom-right pixel, and a bigger y is lower on the screen. If you've done graphs at school, that's upside down, and it catches everyone at least once.

---

## The framebuf toolkit

These are the drawing methods from MicroPython's `framebuf` module, checked against the MicroPython documentation. `c` is the colour: 1 for on, 0 for off. Drawing in 0 is how you rub things out.

| Method | Draws |
|---|---|
| `fill(c)` | The whole screen in one colour. `fill(0)` clears it |
| `pixel(x, y, c)` | One pixel. Leave off `c` to **read** the pixel instead |
| `hline(x, y, w, c)` / `vline(x, y, h, c)` | Fast horizontal or vertical lines |
| `line(x1, y1, x2, y2, c)` | A line at any angle |
| `rect(x, y, w, h, c, f)` | A rectangle outline, or a solid one if `f` is `True` |
| `fill_rect(x, y, w, h, c)` | A solid rectangle |
| `ellipse(x, y, xr, yr, c, f, m)` | An ellipse centred on (x, y) with radii `xr` and `yr`. `f=True` fills it, `m` picks quadrants |
| `poly(x, y, coords, c, f)` | A polygon from an `array` of points, offset by (x, y) |
| `text(s, x, y, c)` | Text in the built-in 8x8 font |
| `scroll(dx, dy)` | Moves everything already drawn |
| `blit(fbuf, x, y, key)` | Copies another framebuffer on, such as an icon (next lesson) |
{:class="table table-single"}

Three things worth knowing:

- **There's no `fill_ellipse()` or `circle()`.** A solid circle is `ellipse(x, y, r, r, 1, True)`. Older tutorials, including an old OLED post of mine, write `fill_ellipse()`, which doesn't exist.
- **`ellipse` and `poly` arrived in MicroPython 1.20.** On older firmware you get `AttributeError`, so update your Pico if you see that.
- **Text has one font, 8x8 pixels, and one size.** That's 16 characters across and 8 lines down on a 128x64 screen. For bigger or nicer text you need PicoGraphics (lesson 10) or a font library.

### Quadrants: half an ellipse

The last argument of `ellipse`, `m`, is a mask that picks which quarters to draw. Bit 0 is the top-right quarter, and the bits go round anticlockwise:

| Bit | Value | Quarter |
|---|---|---|
| 0 | `0b0001` | Top right |
| 1 | `0b0010` | Top left |
| 2 | `0b0100` | Bottom left |
| 3 | `0b1000` | Bottom right |
{:class="table table-single"}

So `0b1100` (bottom left plus bottom right) draws the bottom half of an ellipse: a smile. `0b0011` is the top half: a frown, or a raised eyebrow.

---

## Try the toolkit

This box draws into a 128x64 framebuffer and prints it at half size, one character for each 2x2 block of pixels:

{% capture snakie_code %}import framebuf
from array import array

W, H = 128, 64
fb = framebuf.FrameBuffer(bytearray(W * H // 8), W, H, framebuf.MONO_HLSB)


def show_ascii(screen, w, h):
    """Print the screen at half size: # if any pixel in a 2x2 block is on."""
    for y in range(0, h, 2):
        row = ""
        for x in range(0, w, 2):
            lit = (screen.pixel(x, y) or screen.pixel(x + 1, y)
                   or screen.pixel(x, y + 1) or screen.pixel(x + 1, y + 1))
            row += "#" if lit else "."
        print(row)


fb.fill(0)
fb.rect(0, 0, 128, 64, 1)                          # border
fb.ellipse(24, 20, 12, 12, 1, True)                # solid circle
fb.ellipse(64, 20, 16, 10, 1, False, 0b1100)       # bottom half: a smile
triangle = array("h", [0, 20, 12, 0, 24, 20])      # x, y pairs
fb.poly(92, 6, triangle, 1, True)                  # solid triangle at (92, 6)
fb.hline(8, 50, 112, 1)                            # fast horizontal line
fb.line(8, 58, 120, 42, 1)                         # a line at any angle
show_ascii(fb, W, H)
{% endcapture %}
{% include snakie.html code=snakie_code name="toolkit.py" view="code" %}

Try changing `0b1100` to `0b0011`, or make the triangle hollow by changing its `True` to `False`. (Text is left out here because 8x8 letters turn to mush at half size. Lesson 1's box shows them full size.)

---

## The Robot Dash face

Now the face. The important design choice is that the drawing function takes the **display as an argument**. It doesn't care whether that's a real SSD1306, an SPI OLED or a pretend one, as long as it's a framebuffer:

```mermaid
flowchart LR
    F["draw_face(display, look)"] --> A["SimScreen in Snakie"]
    F --> B["SSD1306_I2C, lesson 3"]
    F --> C["SSD1306_SPI, lesson 8"]
    F --> D["SH1106_I2C, lesson 7"]
```

Each eye is a solid white ellipse with a black pupil drawn on top in colour 0. `look` slides the pupils left (negative) or right (positive):

{% capture snakie_code %}import framebuf

W, H = 128, 64
fb = framebuf.FrameBuffer(bytearray(W * H // 8), W, H, framebuf.MONO_HLSB)


def draw_eye(display, cx, cy, look):
    display.ellipse(cx, cy, 10, 8, 1, True)          # white of the eye
    display.ellipse(cx + look, cy, 4, 4, 0, True)    # pupil, drawn in "off"


def draw_face(display, look=0):
    draw_eye(display, 40, 16, look)                  # left eye
    draw_eye(display, 88, 16, look)                  # right eye
    display.ellipse(64, 28, 12, 6, 1, False, 0b1100) # smile: bottom half only


def show_ascii(screen, w, h):
    for y in range(0, h, 2):
        print("".join("#" if screen.pixel(x, y) or screen.pixel(x + 1, y + 1) else "."
                      for x in range(0, w, 2)))


for look in (-5, 5):
    fb.fill(0)
    draw_face(fb, look)
    show_ascii(fb, W, H)
    print()
{% endcapture %}
{% include snakie.html code=snakie_code name="face.py" view="code" %}

You should see the face twice, looking left and then right.

---

## Seeing it on Snakie's Display

Text art is fine for checking shapes, but the Snakie app has a **Display** instrument that shows a real-looking OLED, even on its simulated device. (If you're new to it, [Snakie Sprites](/learn/snakie_sprites/) lesson 7 introduces it.) Save this file as `simscreen.py` and upload it to the board with right-click, **Upload to board**:

```python
"""A pretend 128x64 OLED for the Snakie Display instrument, or text art anywhere else."""

import binascii
import framebuf

try:
    import instruments as inst    # Snakie's built-in module on its simulated device
except ImportError:
    inst = None                   # not in Snakie: print text art instead


class SimScreen(framebuf.FrameBuffer):
    def __init__(self, width=128, height=64):
        self.width = width
        self.height = height
        self.buffer = bytearray(width * height // 8)
        super().__init__(self.buffer, width, height, framebuf.MONO_HLSB)

    def show(self):
        if inst:
            data = binascii.b2a_base64(self.buffer).decode().strip()
            inst.screen_fb(data, self.width, self.height)
        else:
            for y in range(0, self.height, 2):
                print("".join("#" if self.pixel(x, y) else "." for x in range(0, self.width, 2)))
```

`SimScreen` is a framebuffer with a `show()`, just like the real driver. Then in `face_test.py` the only lines that know which screen you have are the first two:

```python
from simscreen import SimScreen

display = SimScreen()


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

To run it on the real OLED from lesson 3, swap those two lines for the four setup lines from `hello.py`. Everything below them stays the same.

---

## Robot Dash progress

We now have `draw_eye()` and `draw_face()`, and both take the display as their first argument. Keep them: from here on, each lesson adds another function in the same style, and the project lesson puts them all together.

---

## Try it Yourself

1. Give the robot eyebrows: two short `line()` calls above the eyes that tilt inwards to look cross.
2. Swap the smile for a frown using the top-half mask, and move it down so it still fits.
3. Draw a robot antenna with `vline()` and a small solid circle on top. Check its top stays at y 0 or below.
4. **Challenge:** write `draw_face(display, look, mood)` where `mood` is `"happy"`, `"sad"` or `"surprised"` (a small hollow circle for the mouth).

---

## Common Issues

**Problem**: `AttributeError: 'FrameBuffer' object has no attribute 'ellipse'` (or `poly`).
**Solution**: Update the Pico to MicroPython 1.20 or newer.
**Why**: Both methods were added to framebuf in version 1.20.

**Problem**: `AttributeError: ... no attribute 'fill_ellipse'`.
**Solution**: Use `ellipse(x, y, xr, yr, 1, True)`.
**Why**: `fill_ellipse` was never part of framebuf. The fill is an argument.

**Problem**: `TypeError` from `poly()`.
**Solution**: Pass the points as `array("h", [x0, y0, x1, y1, ...])`, a flat list of numbers, not a list of tuples.
**Why**: framebuf reads the points straight out of a buffer of 16-bit numbers.

**Problem**: The shape is upside down or in the wrong place.
**Solution**: Remember y grows **down**. A smile is the bottom half of an ellipse, `0b1100`.
**Why**: Screen coordinates start at the top-left, unlike a maths graph.

---

## Check your understanding

{% quiz %}
? How do you draw a solid circle of radius 5 at (20, 20)?
- [ ] `display.fill_ellipse(20, 20, 5, 5, 1)`
- [ ] `display.circle(20, 20, 5, 1)`
- [x] `display.ellipse(20, 20, 5, 5, 1, True)`
> framebuf has no circle or fill_ellipse. An ellipse with equal radii and f=True is a solid circle.

? Which ellipse mask draws only the bottom half?
- [ ] `0b0011`
- [x] `0b1100`
- [ ] `0b0101`
> Bits 2 and 3 are the bottom-left and bottom-right quarters.

? How many characters of built-in text fit across a 128-pixel screen?
- [ ] 8
- [x] 16
- [ ] 21
> Each character is 8 pixels wide: 128 / 8 = 16.

? Why does `draw_face()` take the display as an argument?
- [ ] It's faster
- [x] So the same function works on any framebuf screen, real or simulated
- [ ] MicroPython requires it
> Only the setup lines need to know which screen you have.
{% endquiz %}
