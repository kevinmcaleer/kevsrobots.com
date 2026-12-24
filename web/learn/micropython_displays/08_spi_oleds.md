---
layout: lesson
title: SPI OLEDs
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/08_spi_oleds.jpg
date: 2026-12-09
previous: 07_the_sh1106_trap.html
next: 09_project_robot_dash_mono.html
description: Wire a 7-pin SPI SSD1306 OLED to SPI1, decode the D0 and D1 labels, time
  a frame, and run the Robot Dash face with only the setup lines changed
percent: 54
duration: 6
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

By the end of this lesson you will be able to wire a 7-pin SPI OLED, drive it with `SSD1306_SPI`, measure how much faster it is than I2C, and move Robot Dash onto it by changing only the setup lines.

---

## Seven pins, confusing labels

SPI OLED modules usually have seven pins. The labels are a leftover from the chip's datasheet and they trip everyone up, so here's what they really are:

| Module pin | What it really is | Pico pin | Physical pin |
|---|---|---|---|
| GND | Ground | GND | 38 |
| VCC | Power | 3V3(OUT) | 36 |
| D0 | **SCK**, the SPI clock | GP10 (SPI1 SCK) | 14 |
| D1 | **MOSI**, data from the Pico | GP11 (SPI1 TX) | 15 |
| RES | Reset, active low | GP14 | 19 |
| DC | Data or Command select | GP12 | 16 |
| CS | Chip Select, active low | GP13 | 17 |
{:class="table table-single"}

```mermaid
flowchart LR
    subgraph Pico
        P10["GP10 SCK"]
        P11["GP11 MOSI"]
        P12["GP12"]
        P13["GP13"]
        P14["GP14"]
    end
    subgraph OLED["SPI OLED"]
        D0["D0"]
        D1["D1"]
        DC["DC"]
        CS["CS"]
        RES["RES"]
    end
    P10 --> D0
    P11 --> D1
    P12 --> DC
    P13 --> CS
    P14 --> RES
```

**DC** tells the chip whether the bytes arriving are commands ("set contrast") or pixel data. **CS** says "I'm talking to you", so other SPI devices can share the clock and data wires. **RES** resets the chip at start-up.

There's no MISO wire, because the screen never sends anything back. That's also why there's no `scan()` for SPI: the only way to test the wiring is to draw something and see if it appears.

Some modules can be switched between I2C and SPI by moving tiny resistors on the back. Every brand does it differently, so check your seller's notes and don't guess with a soldering iron.

> **Teachers**: if you plan to use Pico Display Packs later (lessons 10 to 13), note that the Pack's buttons use GP12, GP13 and GP14, the same pins as this SPI OLED. The two can't be used at once, so collect the SPI OLEDs in before handing out the Packs.

---

## The driver

The same `ssd1306.py` from lesson 3 has an SPI class. From its source:

`SSD1306_SPI(width, height, spi, dc, res, cs, external_vcc=False)`

`dc`, `res` and `cs` are `Pin` objects. You don't need to set them as outputs first: the driver does that, then pulses RES to reset the screen.

One thing we found reading the source: the driver re-initialises the SPI bus at **10,485,760 Hz** (10 x 1024 x 1024) before every write. So whatever `baudrate` you pass to `SPI()`, the screen runs at about 10.5 MHz. That's fine, and well within what the SSD1306 can take.

---

## The same face, on SPI

Save this as `spi_face.py`. Compare it with the lesson 4 face: only the lines in the "setup" block are new.

```python
import time
from machine import Pin, SPI
from ssd1306 import SSD1306_SPI

# ---- setup: the only part that knows which screen we have ----
spi = SPI(1, baudrate=10_000_000, sck=Pin(10), mosi=Pin(11))
display = SSD1306_SPI(128, 64, spi, dc=Pin(12), res=Pin(14), cs=Pin(13))
# ----------------------------------------------------------------


def draw_eye(display, cx, cy, look):
    display.ellipse(cx, cy, 10, 8, 1, True)
    display.ellipse(cx + look, cy, 4, 4, 0, True)


def draw_face(display, look=0):
    draw_eye(display, 40, 16, look)
    draw_eye(display, 88, 16, look)
    display.ellipse(64, 28, 12, 6, 1, False, 0b1100)


display.fill(0)
draw_face(display, look=-3)

start = time.ticks_us()
display.show()
took = time.ticks_diff(time.ticks_us(), start)
print("show() took", took, "microseconds")
```

Now run the same timing on your I2C OLED from lesson 3. Add these lines to the end of `hello.py`:

```python
start = time.ticks_us()
display.show()
print("show() took", time.ticks_diff(time.ticks_us(), start), "microseconds")
```
{: .no-snakie }

(and `import time` at the top). Over I2C at 400 kHz expect something in the region of 25,000 microseconds, close to the 23 ms we worked out in lesson 2. Over SPI the 1,024 bytes take under a millisecond on the wire, so `show()` is mostly Python overhead. Write your two numbers down: that's the difference between "fine for a status screen" and "smooth enough for a game".

---

## Robot Dash progress

Robot Dash now runs on three different screens, and `draw_eye()` and `draw_face()` haven't changed once. In the project lesson we'll put all the pins and screen choices in one block at the top of `main.py`, so switching screens is a matter of changing a couple of lines.

---

## Try it Yourself

1. Print the timing for 10 calls to `show()` in a row and take the average.
2. Pass `baudrate=1_000_000` to `SPI()` and time it again. Does it change? (Re-read "The driver" above before you decide why.)
3. Run the `eyes.py` animation from lesson 6 on the SPI screen by swapping its setup lines.
4. **Challenge:** wire both an I2C OLED and an SPI OLED and show the left eye on one and the right eye on the other.

---

## Common Issues

**Problem**: The screen stays black and there's no error.
**Solution**: Check D0 goes to GP10 and D1 to GP11, then check DC, CS and RES against the table. Make sure the code calls `show()`.
**Why**: SPI never replies, so a wiring mistake doesn't cause an error. It just does nothing.

**Problem**: The picture is garbled or shifted.
**Solution**: Check DC is wired to the pin your code names as `dc`.
**Why**: With DC wrong, the chip mixes up commands and pixel data.

**Problem**: It works, then goes blank when you plug in a Display Pack.
**Solution**: Use the SPI OLED or the Pack, not both.
**Why**: The Pack's buttons are on GP12 to GP15, which clash with DC, CS and RES.

**Problem**: `ValueError: bad SCK pin` (or MOSI).
**Solution**: Use pins that belong to the SPI bus you chose: GP10 and GP11 for SPI1.
**Why**: Each hardware SPI bus can only use certain pins.

---

## Check your understanding

{% quiz %}
? On a 7-pin SPI OLED, which Pico pin does D1 connect to in this course?
- [ ] GP10, SCK
- [x] GP11, MOSI
- [ ] GP12, DC
> D1 is the data line, MOSI. D0 is the clock.

? How do you check an SPI OLED is wired correctly?
- [ ] Run spi.scan()
- [ ] Read its address
- [x] Draw something, call show() and look
> SPI has no addresses and the screen never replies, so there's nothing to scan.

? What does the DC pin do?
- [x] Tells the chip whether the bytes are commands or pixel data
- [ ] Supplies direct current
- [ ] Selects which screen to talk to
> DC is Data/Command. CS is the one that selects the device.
{% endquiz %}
