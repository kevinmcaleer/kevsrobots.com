---
layout: lesson
title: 'Project: Robot Dash on a Mono OLED'
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/09_project_robot_dash_mono.jpg
date: 2026-12-09
previous: 08_spi_oleds.html
next: 10_meet_picographics.html
description: Put every piece together into a complete main.py for Robot Dash on an
  SSD1306 OLED, with a face that reacts to distance, a distance bar, uptime, a battery
  icon and a burn-in guard
percent: 60
duration: 11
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

By the end of this lesson you will be able to build the complete mono Robot Dash, save it as `main.py` so it starts by itself, and change its screen, pins and behaviour from one settings block.

---

## What we're building

Robot Dash is a status screen a robot could wear. Everything on it comes from earlier lessons:

| Part of the screen | Where it came from | What it shows |
|---|---|---|
| Two eyes and a mouth (top) | Lessons 4 and 6 | Blinks every few seconds. Glances around when the way is clear, stares straight ahead with a worried "o" mouth when something is close |
| Distance bar and number (middle) | Lesson 4 | The potentiometer, read as 0 to 100 cm |
| Wheel, uptime and battery (bottom) | Lessons 5 and 6 | Hours, minutes and seconds since power-up, and a battery level |
{:class="table table-single"}

```mermaid
flowchart TB
    S["Settings block: pins, address, contrast"] --> L
    P["Potentiometer on GP26"] --> R["read_distance_cm()"]
    R --> L["Main loop, every 50 ms"]
    T["ticks_ms() timers: blink, glance, uptime"] --> L
    L --> F["draw_face()"]
    L --> D["draw_distance()"]
    L --> U["draw_status()"]
    F --> B["display.show()"]
    D --> B
    U --> B
```

---

## The parts

- The SSD1306 I2C OLED from lesson 3: GND, VCC to 3V3 (pin 36), SCL to GP5, SDA to GP4
- A 10k potentiometer: outer legs to 3V3 and GND, middle leg (the wiper) to GP26
- The `ssd1306.py` driver on the Pico (lesson 3 shows three ways to install it)

The potentiometer stands in for a distance sensor such as an ultrasonic rangefinder. Turning it is like the robot driving towards or away from a wall. When you fit a real sensor later, only `read_distance_cm()` needs to change.

---

## The code

Here's the whole program. Read it top to bottom once before you run it: every section has a heading comment.

```python
# main.py - Robot Dash on a 128x64 SSD1306 OLED
import framebuf
import random
import time
from machine import ADC, I2C, Pin
from ssd1306 import SSD1306_I2C

# ---- Settings: change these, not the code below ----
I2C_SDA = 4             # GP4
I2C_SCL = 5             # GP5
OLED_ADDR = 0x3C        # 0x3D on some modules: run scan.py to check
POT_PIN = 26            # GP26 (ADC0): the pretend distance sensor
CONTRAST = 100          # 0 to 255: lower is kinder to the OLED
NEAR_CM = 20            # closer than this and the robot looks worried
BATTERY_PERCENT = 80    # no battery monitor yet: swap in a real reading later

# ---- Icons (MONO_HLSB, from lesson 5) ----
BATTERY = bytearray([
    0x7F, 0xFC, 0x40, 0x04, 0x40, 0x07, 0x40, 0x07,
    0x40, 0x07, 0x40, 0x04, 0x7F, 0xFC, 0x00, 0x00,
])
WHEEL = bytearray([0x3C, 0x42, 0x99, 0xA5, 0xA5, 0x99, 0x42, 0x3C])
battery_icon = framebuf.FrameBuffer(BATTERY, 16, 8, framebuf.MONO_HLSB)
wheel_icon = framebuf.FrameBuffer(WHEEL, 8, 8, framebuf.MONO_HLSB)


# ---- Reading the "sensor" ----
def read_distance_cm(pot):
    raw = pot.read_u16()          # 0 to 65535 from the ADC
    return raw * 100 // 65535     # scale to 0 to 100 cm


# ---- Drawing: every function takes the display first ----
def draw_eye(display, cx, cy, look, is_open):
    if is_open:
        display.ellipse(cx, cy, 10, 8, 1, True)          # white of the eye
        display.ellipse(cx + look, cy, 4, 4, 0, True)    # pupil
    else:
        display.hline(cx - 10, cy, 21, 1)                # closed eye


def draw_face(display, look, is_open, worried, dx):
    draw_eye(display, 40 + dx, 16, look, is_open)
    draw_eye(display, 88 + dx, 16, look, is_open)
    if worried:
        display.ellipse(64 + dx, 30, 4, 3, 1)            # small "o" mouth
    else:
        display.ellipse(64 + dx, 28, 12, 6, 1, False, 0b1100)  # smile


def draw_distance(display, cm, dx):
    display.rect(dx, 40, 82, 9, 1)                       # bar outline
    display.fill_rect(dx + 1, 41, cm * 80 // 100, 7, 1)  # 80 pixels = 100 cm
    display.text(str(cm) + "cm", 86 + dx, 41, 1)


def draw_status(display, seconds, percent, dx):
    hours = seconds // 3600
    minutes = seconds // 60 % 60
    secs = seconds % 60
    display.blit(wheel_icon, dx, 54, 0)
    display.text("{}:{:02}:{:02}".format(hours, minutes, secs), 12 + dx, 54, 1)
    display.blit(battery_icon, 110 + dx, 54, 0)
    display.fill_rect(112 + dx, 56, percent * 11 // 100, 3, 1)


# ---- Setup ----
i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=400_000)
display = SSD1306_I2C(128, 64, i2c, addr=OLED_ADDR)
display.contrast(CONTRAST)
pot = ADC(POT_PIN)

start = time.ticks_ms()
blink_open = True
next_blink = time.ticks_add(start, random.randint(2000, 5000))
look = 0
next_glance = start

# ---- Main loop ----
while True:
    now = time.ticks_ms()
    cm = read_distance_cm(pot)
    worried = cm < NEAR_CM

    # Blink: open for 2 to 5 s, closed for 150 ms
    if time.ticks_diff(now, next_blink) >= 0:
        blink_open = not blink_open
        wait = random.randint(2000, 5000) if blink_open else 150
        next_blink = time.ticks_add(now, wait)

    # Where to look: straight at the obstacle when it's close, glance around when it isn't
    if worried:
        look = 0
    elif time.ticks_diff(now, next_glance) >= 0:
        look = random.choice((-5, 0, 5))
        next_glance = time.ticks_add(now, 1500)

    # Burn-in guard: shift everything 1 pixel right every other minute
    seconds = time.ticks_diff(now, start) // 1000
    dx = (seconds // 60) % 2

    display.fill(0)
    draw_face(display, look, blink_open, worried, dx)
    draw_distance(display, cm, dx)
    draw_status(display, seconds, BATTERY_PERCENT, dx)
    display.show()

    time.sleep_ms(50)
```

A few things worth pointing out:

- **The settings block.** Pins, the I2C address, contrast and the "near" distance are all at the top. Move the screen to different pins, or switch to an SPI screen, and you change this block and the two setup lines, nothing else.
- **`read_distance_cm()`** scales the ADC's 0 to 65535 into 0 to 100. Using `//` keeps it a whole number, so the text doesn't jump between "42cm" and "42.07cm".
- **Every drawing function takes `display` first** and a `dx` offset. That `dx` is the burn-in guard: every other minute the whole picture moves one pixel to the right, so no pixel is lit for hours on end. The contrast is set to 100 out of 255 for the same reason.
- **Three timers, no long sleeps.** Blinking, glancing and the uptime all use `ticks_ms()` and `ticks_diff()`, so the loop never stops and the bar always follows the knob.
- **The battery is honest.** There's no battery monitor wired yet, so `BATTERY_PERCENT` is a fixed number in the settings. When your robot has a real reading, pass that into `draw_status()` instead.

The uptime uses `ticks_ms()`, which counts from when the Pico started. It wraps round after about 12 days, so for a robot that runs for weeks you'd count minutes yourself instead.

---

## Save it so it runs by itself

MicroPython runs a file called `main.py` automatically when the Pico powers up. To make Robot Dash start on its own:

1. In **Thonny**, open the program, choose **File, Save as, Raspberry Pi Pico**, and name it `main.py`. Make sure `ssd1306.py` is on the Pico too.
2. Or with **mpremote** from your computer: `mpremote cp main.py :main.py`
3. Unplug the USB cable and power the Pico from a USB power bank or your robot's battery. The face should wake up within a second.

To stop it and get back to the REPL, connect Thonny and press the **Stop** button (or Ctrl+C in a terminal).

---

## No hardware? Try it here

This version swaps the OLED for the `SimScreen` from lesson 4 and the knob for a pretend drive up to a wall and back. In the Snakie app with the **Display** instrument open, it animates on the simulated OLED. Anywhere without that instrument it prints every tenth frame as half-size text art.

{% capture snakie_code %}# Robot Dash with no hardware: SimScreen instead of an OLED, a sweep instead of the knob
import binascii
import framebuf
import random
import time

try:
    import instruments as inst      # Snakie's Display instrument
except ImportError:
    inst = None                     # anywhere else: print text art


class SimScreen(framebuf.FrameBuffer):
    def __init__(self, width=128, height=64):
        self.width = width
        self.height = height
        self.buffer = bytearray(width * height // 8)
        self.frames = 0
        super().__init__(self.buffer, width, height, framebuf.MONO_HLSB)

    def show(self):
        self.frames += 1
        if inst:
            data = binascii.b2a_base64(self.buffer).decode().strip()
            inst.screen_fb(data, self.width, self.height)
        elif self.frames % 10 == 1:     # text art is slow to read: every 10th frame
            for y in range(0, self.height, 2):
                print("".join("#" if self.pixel(x, y) or self.pixel(x, y + 1) else "."
                              for x in range(0, self.width, 2)))
            print()


BATTERY = bytearray([
    0x7F, 0xFC, 0x40, 0x04, 0x40, 0x07, 0x40, 0x07,
    0x40, 0x07, 0x40, 0x04, 0x7F, 0xFC, 0x00, 0x00,
])
WHEEL = bytearray([0x3C, 0x42, 0x99, 0xA5, 0xA5, 0x99, 0x42, 0x3C])
battery_icon = framebuf.FrameBuffer(BATTERY, 16, 8, framebuf.MONO_HLSB)
wheel_icon = framebuf.FrameBuffer(WHEEL, 8, 8, framebuf.MONO_HLSB)
NEAR_CM = 20


def draw_eye(display, cx, cy, look, is_open):
    if is_open:
        display.ellipse(cx, cy, 10, 8, 1, True)
        display.ellipse(cx + look, cy, 4, 4, 0, True)
    else:
        display.hline(cx - 10, cy, 21, 1)


def draw_face(display, look, is_open, worried, dx):
    draw_eye(display, 40 + dx, 16, look, is_open)
    draw_eye(display, 88 + dx, 16, look, is_open)
    if worried:
        display.ellipse(64 + dx, 30, 4, 3, 1)
    else:
        display.ellipse(64 + dx, 28, 12, 6, 1, False, 0b1100)


def draw_distance(display, cm, dx):
    display.rect(dx, 40, 82, 9, 1)
    display.fill_rect(dx + 1, 41, cm * 80 // 100, 7, 1)
    display.text(str(cm) + "cm", 86 + dx, 41, 1)


def draw_status(display, seconds, percent, dx):
    hours = seconds // 3600
    minutes = seconds // 60 % 60
    secs = seconds % 60
    display.blit(wheel_icon, dx, 54, 0)
    display.text("{}:{:02}:{:02}".format(hours, minutes, secs), 12 + dx, 54, 1)
    display.blit(battery_icon, 110 + dx, 54, 0)
    display.fill_rect(112 + dx, 56, percent * 11 // 100, 3, 1)


display = SimScreen()
start = time.ticks_ms()

for frame in range(40):
    cm = 100 - frame * 5 if frame < 20 else (frame - 20) * 5   # pretend the robot drives up to a wall and back
    worried = cm < NEAR_CM
    look = 0 if worried else random.choice((-5, 0, 5))
    seconds = time.ticks_diff(time.ticks_ms(), start) // 1000
    display.fill(0)
    draw_face(display, look, frame % 15 != 7, worried, 0)
    draw_distance(display, cm, 0)
    draw_status(display, seconds, 80, 0)
    display.show()
    time.sleep_ms(100)
{% endcapture %}
{% include snakie.html code=snakie_code name="robot_dash_sim.py" view="code" %}

Compare the drawing functions with `main.py`. They're identical: only the screen and the source of `cm` have changed.

> **Teachers**: `main.py` starts automatically, which surprises learners who then can't get to the REPL on a shared Pico. Show the class how to press Stop in Thonny first. The last-resort fix for a Pico that won't stop is Raspberry Pi's `flash_nuke.uf2`, which wipes the whole board, including any other class's files, and then MicroPython has to be installed again. Ask learners to keep a copy of their programs on the computer, not only on the Pico.

---

## Try it Yourself

1. Change `NEAR_CM` to 40 and `CONTRAST` to 30. How low can the contrast go and still be readable in your room?
2. Make the bar flash (draw it only on every other frame) when the distance is under 10 cm.
3. Add a "sleep" mode: if the knob hasn't moved for two minutes, call `display.poweroff()`, and wake up when it moves.
4. **Challenge:** swap the potentiometer for a real distance sensor. Only `read_distance_cm()` should need to change, and it must still return a whole number from 0 to 100.

---

## Common Issues

**Problem**: It runs from Thonny but not on battery power.
**Solution**: Check the file on the Pico is called exactly `main.py`, and that `ssd1306.py` is on the Pico too.
**Why**: Only `main.py` runs at power-up, and it can only import files on the board.

**Problem**: The bar is full when the knob is at the "near" end.
**Solution**: Swap the two outer legs of the potentiometer, or use `cm = 100 - cm` in `read_distance_cm()`.
**Why**: Which way is "more" depends on which outer leg goes to 3V3.

**Problem**: The bar never quite reaches 0 or 100.
**Solution**: Clamp the reading: `return min(100, max(0, raw * 100 // 65535))`, and accept a centimetre or two at the ends.
**Why**: Real potentiometers and the Pico's ADC don't quite reach the very ends of their range.

**Problem**: `OSError: [Errno 5] EIO` at start-up.
**Solution**: Check the wiring and `OLED_ADDR`. Run `scan.py` from lesson 3.
**Why**: Nothing answered at the address the program used.

---

## Check your understanding

{% quiz %}
? What makes `main.py` special on a Pico?
- [ ] It runs faster
- [x] MicroPython runs it automatically at power-up
- [ ] It's the only file that can import drivers
> MicroPython looks for main.py when it starts and runs it.

? What is the `dx` argument in each drawing function for?
- [ ] Choosing the font
- [x] Moving the whole picture by a pixel every other minute, to spread OLED wear
- [ ] The distance reading
> A picture that never moves burns in. Shifting it one pixel spreads the wear.

? You fit a real distance sensor. Which part of the program should change?
- [ ] The drawing functions
- [ ] The main loop's timers
- [x] read_distance_cm()
> Keeping the sensor reading in one function means the rest of the program doesn't care where the number comes from.
{% endquiz %}
