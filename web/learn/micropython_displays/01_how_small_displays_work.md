---
layout: lesson
title: How Small Displays Work
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/01_how_small_displays_work.jpg
date: 2026-12-09
previous: 00_intro.html
next: 02_i2c_or_spi_for_a_screen.html
description: OLED, LCD, e-paper and LED matrix screens compared, the driver chip behind
  the glass, and the framebuffer idea with the memory maths that goes with it
percent: 12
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

By the end of this lesson you will be able to name the four common kinds of small screen, explain what a framebuffer is, and work out how much of the Pico's memory a screen will need.

---

## Four kinds of small screen

Walk round a maker shop and you'll see four families of screen. They all show pixels, but they make light (or don't) in very different ways.

| Type | How it makes a picture | Good at | Watch out for |
|---|---|---|---|
| OLED | Every pixel is a tiny LED that makes its own light | Deep blacks, crisp, low power when mostly dark | Small sizes, and pixels that stay lit for months wear (burn-in) |
| LCD (TFT, IPS) | Liquid crystals act as shutters in front of a **backlight** | Colour, bigger sizes, cheap | The backlight uses power even for a black screen |
| E-paper (e-ink) | Tiny charged particles move to the front or back | Readable in sunlight, keeps its picture with **no power** | Slow refresh, a second or more, often with a flash |
| LED matrix | A grid of separate LEDs, often RGB | Bright, visible across a room | Very low resolution, such as 16x16 or 53x11 |
{:class="table table-single"}

For a robot's face, an OLED is hard to beat: cheap, sharp and readable at an angle. For colour, an IPS LCD such as the Pimoroni Pico Display Pack is the usual step up. We'll use both.

---

## The glass and the driver chip

The bit you look at is only half the screen. Glued to the back of the glass, or on the little circuit board, is a **driver chip**. It has its own memory holding one bit (or a few bytes) for every pixel, and it spends all day refreshing the glass from that memory.

Your Pico never touches the pixels directly. It talks to the driver chip over a bus such as I2C or SPI and says "here are the new pixel values". That's why the chip's name, such as **SSD1306**, **SH1106** or **ST7789**, matters more than the shop's description of the screen. The chip decides which driver code you need.

---

## The framebuffer idea

If the Pico sent every dot to the screen the moment you drew it, a line would mean hundreds of tiny messages. Instead MicroPython keeps a copy of the whole picture in its own RAM. That copy is the **framebuffer**.

```mermaid
flowchart LR
    A["Your code: text, rect, line"] --> B["Framebuffer in the Pico's RAM"]
    B -- "show() or update()" --> C["Bus: I2C or SPI"]
    C --> D["Driver chip, e.g. SSD1306"]
    D --> E["Pixels on the glass"]
```

You draw into RAM as much as you like, which is fast and invisible. When the picture is ready you call `show()` (or `update()` in PicoGraphics) and the whole buffer is sent in one go. Forgetting that call is the most common "my screen is blank" bug there is.

Try it. This box makes a tiny 24x8 framebuffer, draws into it, and prints each pixel as `#` (on) or `.` (off):

{% capture snakie_code %}import framebuf

W, H = 24, 8
buf = bytearray(W * H // 8)   # 1 bit per pixel: 24 x 8 / 8 = 24 bytes
fb = framebuf.FrameBuffer(buf, W, H, framebuf.MONO_HLSB)

fb.fill(0)                 # all pixels off
fb.text("Hi", 0, 0, 1)     # 8x8 letters
fb.rect(17, 1, 6, 6, 1)    # a small square outline
fb.pixel(19, 3, 1)         # one dot inside it

for y in range(H):
    print("".join("#" if fb.pixel(x, y) else "." for x in range(W)))

print(len(buf), "bytes hold this picture")
{% endcapture %}
{% include snakie.html code=snakie_code name="tiny_framebuffer.py" view="code" %}

Change the text to `"Bot"`, or make the square bigger, and run it again. Notice that nothing is "on screen" until the `for` loop reads the buffer and prints it. That loop is doing the job `show()` does for a real display.

---

## How much memory does a screen need?

A framebuffer costs RAM, and the Pico doesn't have much. Here is the sum for three screens in this course, as Python you can run:

{% capture snakie_code %}# Bytes for a framebuffer = width x height x bits per pixel / 8

# 0.96" OLED: 128 x 64, 1 bit per pixel (on or off)
oled = 128 * 64 * 1 // 8
print("SSD1306 OLED 128x64 mono:", oled, "bytes")

# Pico Display Pack: 240 x 135, 16 bits per pixel (RGB565 colour)
pack = 240 * 135 * 16 // 8
print("Display Pack 240x135, 16-bit:", pack, "bytes")

# Pico Display Pack 2.0 or 2.8: 320 x 240, 16 bits per pixel
pack2 = 320 * 240 * 16 // 8
print("Display Pack 2.0 320x240, 16-bit:", pack2, "bytes")

PICO_RAM = 264 * 1024     # RP2040 (Pico, Pico W)
PICO2_RAM = 520 * 1024    # RP2350 (Pico 2, Pico 2 W)
print("320x240 uses", pack2 * 100 // PICO_RAM, "% of a Pico's RAM")
print("320x240 uses", pack2 * 100 // PICO2_RAM, "% of a Pico 2's RAM")
{% endcapture %}
{% include snakie.html code=snakie_code name="screen_memory.py" view="code" %}

The mono OLED needs just **1,024 bytes**. The little colour Display Pack needs **64,800 bytes** at 16-bit colour, and a 320x240 screen needs **153,600 bytes**, well over half of a Pico's 264 KB. It's worse than it looks, because MicroPython itself, your program and its variables share that RAM: Pimoroni's own notes say MicroPython has only about 192 KB free on an RP2040. That's why colour libraries offer cheaper colour modes, which we'll weigh up in lesson 11.

---

## Robot Dash progress

Robot Dash starts life on a 128x64 mono OLED. From the sums above, its framebuffer costs 1 KB, so we have plenty of memory left for code, icons and the potentiometer reading. Keep the diagram above in mind: every lesson from here adds something to the left-hand box, "your code".

---

## Try it Yourself

1. In the first box, change `W, H` to `32, 16` and draw your initials. How many bytes does the buffer use now?
2. Add a line to the memory box for a 128x32 OLED, and one for a 296x128 mono e-ink screen.
3. **Challenge:** a 240x240 screen in 8-bit colour (1 byte per pixel). Will it fit on a Pico more easily than the 320x240 16-bit screen? By how many bytes?

---

## Common Issues

**Problem**: I drew something and the screen didn't change.
**Solution**: Call `show()` (framebuf drivers) or `update()` (PicoGraphics) after drawing.
**Why**: Drawing only changes the framebuffer in RAM. The screen only changes when the buffer is sent.

**Problem**: `MemoryError` when creating a colour display.
**Solution**: Use a smaller colour mode, a smaller screen, or a Pico 2 with more RAM.
**Why**: The framebuffer has to fit in one block of free memory, and a big colour one may not.

**Problem**: The shop listing says "SSD1306" but nothing works.
**Solution**: Look for the driver chip's name on the module or in the seller's datasheet before choosing a driver.
**Why**: The chip decides the driver. Lesson 7 shows the most common mix-up.

---

## Check your understanding

{% quiz %}
? Which type of screen keeps its picture with the power switched off?
- [ ] OLED
- [ ] LCD
- [x] E-paper
- [ ] LED matrix
> E-paper's particles stay where they were put, so the image stays with no power at all.

? What is a framebuffer?
- [ ] A plastic frame around the screen
- [x] A copy of the picture held in the Pico's RAM, sent to the screen in one go
- [ ] The memory inside the driver chip
> You draw into the framebuffer, then show() sends it over the bus to the driver chip.

? How many bytes does a 128x64 mono framebuffer need?
- [ ] 8,192
- [x] 1,024
- [ ] 128
> 128 x 64 = 8,192 pixels, at 1 bit each, is 8,192 / 8 = 1,024 bytes.

? Why does an LCD use power even when it shows black?
- [x] Its backlight is still on behind the liquid crystals
- [ ] Black pixels use the most power
- [ ] The driver chip refreshes faster on black
> LCD pixels are shutters in front of a backlight. OLED pixels make their own light, so black is off.
{% endquiz %}
