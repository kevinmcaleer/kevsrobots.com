---
layout: lesson
title: Icons and Bitmaps
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/05_icons_and_bitmaps.jpg
date: 2026-12-09
previous: 04_drawing_with_framebuf.html
next: 06_animation_and_speed.html
description: Store small pictures as bytes, understand the MONO_HLSB, MONO_VLSB and
  MONO_HMSB layouts, paint your own icons and blit them with transparency
percent: 36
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

By the end of this lesson you will be able to turn a small picture into a `bytearray`, choose the right byte layout for it, and stamp it onto the screen with `blit()`, with or without a transparent background.

---

## Pictures are just bytes

On a mono screen every pixel is on or off, one bit. Eight pixels fit in one byte. So an 8x8 icon is 64 bits, which is **8 bytes**, and a 16x16 icon is 32 bytes. Drawing an icon with `ellipse()` and `line()` every frame works, but storing it as bytes is smaller, faster and lets you draw things shapes can't, such as a battery or a wheel.

The only question is **which** eight pixels go into each byte. framebuf supports three answers for mono pictures:

| Format | Each byte is | Bit order | Used by |
|---|---|---|---|
| `MONO_HLSB` | A **horizontal** run of 8 pixels | Most significant bit on the **left** | Most icon tools, and the painter below |
| `MONO_HMSB` | A horizontal run of 8 pixels | Least significant bit on the left | Some other drivers and tools |
| `MONO_VLSB` | A **vertical** strip of 8 pixels | Least significant bit at the **top** | The SSD1306's own memory layout |
{:class="table table-single"}

```mermaid
flowchart LR
    subgraph HLSB["MONO_HLSB: one byte = one row of 8"]
        H["byte 0 = row 0, x 0 to 7"]
    end
    subgraph VLSB["MONO_VLSB: one byte = one column of 8"]
        V["byte 0 = column 0, y 0 to 7"]
    end
```

The SSD1306 stores its pixels in 8-pixel-tall strips called **pages**, so its framebuffer is VLSB. Your icons don't have to match: `blit()` converts between layouts as it copies. What matters is that you tell framebuf the layout your **icon's** bytes are in.

---

## Same arrow, two layouts

Here's an 8x8 arrow stored both ways. The bytes are completely different, yet both draw the same picture. The third version shows what happens if you use the wrong layout:

{% capture snakie_code %}import framebuf

# An arrow pointing right. Same picture, two byte layouts.
ARROW_HLSB = bytearray([0x08, 0x0C, 0xFE, 0xFF, 0xFE, 0x0C, 0x08, 0x00])  # one byte per row
ARROW_VLSB = bytearray([0x1C, 0x1C, 0x1C, 0x1C, 0x7F, 0x3E, 0x1C, 0x08])  # one byte per column


def show(fb, title):
    print(title)
    for y in range(8):
        print("  " + "".join("#" if fb.pixel(x, y) else "." for x in range(8)))


show(framebuf.FrameBuffer(ARROW_HLSB, 8, 8, framebuf.MONO_HLSB), "HLSB bytes read as HLSB:")
show(framebuf.FrameBuffer(ARROW_VLSB, 8, 8, framebuf.MONO_VLSB), "VLSB bytes read as VLSB:")
show(framebuf.FrameBuffer(ARROW_HLSB, 8, 8, framebuf.MONO_VLSB), "HLSB bytes read as VLSB (wrong!):")
{% endcapture %}
{% include snakie.html code=snakie_code name="layouts.py" view="code" %}

Look at the first byte of each. In HLSB, `0x08` is `0b00001000`: the top row, with one pixel lit at x 4. In VLSB, `0x1C` is `0b00011100`: the left column, with pixels lit at y 2, 3 and 4. Read the wrong way, the rows become columns and the arrow points **up**. With a less tidy picture it just looks scrambled. If an icon ever comes out on its side, mirrored or like it's been through a blender, the layout is the first thing to check.

---

## Paint your own

Click squares to paint a 16x16 icon. The painter writes the `bytearray` for you, and the framebuf code to use it, in HLSB or VLSB.

{% include oled_painter.html %}

Paint a wheel or a smiley and copy the code. The painter is only a picture of a screen, so finish by pasting the bytes into a program and blitting them on your real OLED, as in the next box.

---

## Blit and transparency

`blit(icon, x, y, key)` copies one framebuffer onto another. The `key` is a colour to skip: pixels in the icon that equal `key` aren't copied, so whatever is underneath shows through.

- `key=-1` (the default): copy every pixel. The icon's black background rubs out what was there.
- `key=0`: skip the icon's "off" pixels. Only its lit pixels are drawn, so it sits on top like a sticker.

Here are the two Robot Dash icons, a 16x8 battery and an 8x8 wheel, blitted onto a striped background so you can see the difference:

{% capture snakie_code %}import framebuf

# 16x8 battery outline, MONO_HLSB: 2 bytes per row, 8 rows
BATTERY = bytearray([
    0x7F, 0xFC, 0x40, 0x04, 0x40, 0x07, 0x40, 0x07,
    0x40, 0x07, 0x40, 0x04, 0x7F, 0xFC, 0x00, 0x00,
])
# 8x8 wheel, MONO_HLSB: 1 byte per row
WHEEL = bytearray([0x3C, 0x42, 0x99, 0xA5, 0xA5, 0x99, 0x42, 0x3C])

battery_icon = framebuf.FrameBuffer(BATTERY, 16, 8, framebuf.MONO_HLSB)
wheel_icon = framebuf.FrameBuffer(WHEEL, 8, 8, framebuf.MONO_HLSB)

W, H = 48, 10
screen = framebuf.FrameBuffer(bytearray(W * H // 8), W, H, framebuf.MONO_HLSB)


def draw_battery(display, x, y, percent):
    display.blit(battery_icon, x, y, 0)                # outline only
    display.fill_rect(x + 2, y + 2, percent * 11 // 100, 3, 1)   # 11 pixels inside


screen.fill(0)
for x in range(0, W, 2):
    screen.vline(x, 0, H, 1)                           # stripes to show transparency
screen.blit(wheel_icon, 2, 1)                          # key -1: black box round the wheel
screen.blit(wheel_icon, 14, 1, 0)                      # key 0: stripes show through
draw_battery(screen, 28, 1, 60)

for y in range(H):
    print("".join("#" if screen.pixel(x, y) else "." for x in range(W)))
{% endcapture %}
{% include snakie.html code=snakie_code name="icons.py" view="code" %}

The first wheel has a solid black square round it. The second lets the stripes show through its gaps. The battery is drawn the same way, then `fill_rect` fills it to the level we ask for, so one icon covers every charge level.

---

## Robot Dash progress

Robot Dash gets `BATTERY`, `WHEEL` and `draw_battery(display, x, y, percent)`. They'll sit on the bottom line of the screen, with the uptime between them. We don't have a real battery reading yet, so the project will pass in a fixed number for now and you can wire up your robot's own battery monitor later.

---

## Try it Yourself

1. Change `draw_battery`'s `60` to `0`, `25` and `100`. Does the fill stay inside the outline every time?
2. Paint a 16x16 smiley in the painter, switch it to VLSB, and blit it with `framebuf.MONO_VLSB`.
3. Add a "charging" lightning bolt: paint an 8x8 bolt and blit it with `key=0` over the battery.
4. **Challenge:** write `flip_h(icon_bytes)` that mirrors an 8x8 HLSB icon left to right. (Hint: each byte is one row, so reverse the bits of each byte.)

---

## Common Issues

**Problem**: The icon looks scrambled, flipped or diagonal.
**Solution**: Check the format in `framebuf.FrameBuffer(...)` matches the tool that made the bytes (usually `MONO_HLSB`).
**Why**: The same bytes mean different pixels in each layout.

**Problem**: A black box appears round the icon and hides what's behind it.
**Solution**: Pass `0` as the key: `display.blit(icon, x, y, 0)`.
**Why**: With the default key of -1 every pixel is copied, including the "off" ones.

**Problem**: `ValueError` when you make the icon's FrameBuffer.
**Solution**: Make the `bytearray` long enough: for HLSB that's `(width + 7) // 8` bytes per row, times the height.
**Why**: framebuf checks the buffer is big enough for the width and height you gave it, and each HLSB row uses whole bytes.

---

## Check your understanding

{% quiz %}
? How many bytes does a 16x16 mono icon need?
- [ ] 16
- [x] 32
- [ ] 256
> 16 x 16 = 256 pixels, at 8 pixels per byte, is 32 bytes.

? In MONO_VLSB, what does one byte hold?
- [ ] A horizontal row of 8 pixels, left bit first
- [x] A vertical strip of 8 pixels, lowest bit at the top
- [ ] One pixel's brightness
> VLSB is vertical, least significant bit at the top. It's the SSD1306's own layout.

? You blit an icon and it rubs out the stripes behind it. What fixes that?
- [ ] Use MONO_VLSB
- [x] Pass `key=0` so the icon's off pixels are skipped
- [ ] Call show() twice
> The key colour is treated as transparent.
{% endquiz %}
