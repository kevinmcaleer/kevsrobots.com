---
layout: lesson
title: 'Project: Robot Dash in Colour'
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/13_project_robot_dash_colour.jpg
date: 2026-12-09
previous: 12_picographics_on_other_screens.html
next: 14_summary.html
description: Build a three-page colour Robot Dash on a Pimoroni Pico Display Pack,
  with a face, a traffic-light distance gauge and a stats page, switched with debounced
  buttons and mirrored on the RGB LED
percent: 84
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

By the end of this lesson you will be able to build a multi-page colour status screen with PicoGraphics, switch pages with debounced buttons, and make the RGB LED and gauge change colour with the distance.

---

## What we're building

The mono Robot Dash squeezed everything onto one 128x64 screen. With 240x135 pixels in colour we can spread out, so the colour version has three **pages**:

| Page | Shows |
|---|---|
| 1. Face | Big eyes that blink and glance around, a smile, or a worried "o" when something is close |
| 2. Distance | The distance in large text, and a gauge that turns green, amber or red |
| 3. Stats | Uptime, battery level, the "near" setting and whether the backlight is on |
{:class="table table-single"}

The buttons work like this: **A** goes to the previous page, **B** to the next, and **X** switches the backlight off and on. The **RGB LED** always shows the distance colour, whichever page is on screen, so you can see at a glance how close the robot is to the wall.

```mermaid
stateDiagram-v2
    [*] --> Face
    Face --> Distance: B
    Distance --> Stats: B
    Stats --> Face: B
    Face --> Stats: A
    Stats --> Distance: A
    Distance --> Face: A
```

---

## The parts

- A Raspberry Pi Pico (or Pico W, Pico 2, Pico 2 W) running Pimoroni's MicroPython firmware for that board (lesson 10)
- A Pimoroni Pico Display Pack (1.14 inch, 240x135) plugged onto the Pico
- The 10k potentiometer from before: outer legs to 3V3 and GND, wiper to **GP26**

GP26 is free with the 1.14 inch Pack fitted, so the potentiometer keeps working. The Pack sits on top of the Pico's pins, so to reach 3V3, GND and GP26 for the knob, use an expander such as Pimoroni's Pico Omnibus or Pico Decker, which give the Pack and your wires a header each. Unplug the SPI OLED from lesson 8 first: its DC, CS and RES pins (GP12 to GP14) are the Pack's buttons.

---

## Debouncing the buttons

A button's contacts bounce as they close, so one press can read as several. On top of that, the main loop runs many times while your finger is down, and we want one page turn per press, not one per loop.

The `pressed()` function in the program solves both. It remembers each button's last reading and only reports a press on the **change** from released (1) to pressed (0), and then ignores that button for 200 ms. Holding the button down doesn't repeat, and a bouncy contact doesn't skip pages.

---

## Drawing a smile without ellipse quadrants

PicoGraphics has no half-ellipse like framebuf's quadrant mask. Here's a trick instead: draw a white circle, then draw a background-coloured circle of the same size a few pixels higher. What's left is a crescent: a smile. The worried mouth is the same idea, a small circle with a smaller background-coloured one inside it.

---

## The code

Save this as `main.py` on the Pico so it starts at power-up:

```python
# main.py - Robot Dash in colour on a Pimoroni Pico Display Pack
import random
import time
from machine import ADC, Pin
from picographics import PicoGraphics, DISPLAY_PICO_DISPLAY
from pimoroni import RGBLED

# ---- Settings ----
POT_PIN = 26             # GP26 (ADC0): free with the Display Pack fitted
NEAR_CM = 20             # red below this
MID_CM = 50              # amber below this, green above
BACKLIGHT = 0.5          # 0.0 to 1.0
BATTERY_PERCENT = 80     # no battery monitor yet: swap in a real reading later
PAGES = ("Face", "Distance", "Stats")

# ---- Display Pack hardware ----
display = PicoGraphics(display=DISPLAY_PICO_DISPLAY, rotate=0)
display.set_backlight(BACKLIGHT)
display.set_font("bitmap8")
WIDTH, HEIGHT = display.get_bounds()

led = RGBLED(6, 7, 8)                   # the Display Pack 2.8" uses 26, 27, 28
pot = ADC(POT_PIN)
buttons = {
    "A": Pin(12, Pin.IN, Pin.PULL_UP),
    "B": Pin(13, Pin.IN, Pin.PULL_UP),
    "X": Pin(14, Pin.IN, Pin.PULL_UP),
}

# ---- Pens: made once, never inside the loop ----
BG = display.create_pen(10, 20, 40)
WHITE = display.create_pen(255, 255, 255)
BLACK = display.create_pen(0, 0, 0)
GREY = display.create_pen(80, 80, 80)
BAR = display.create_pen(0, 120, 200)
GREEN = display.create_pen(0, 200, 0)
AMBER = display.create_pen(255, 160, 0)
RED = display.create_pen(220, 0, 0)


# ---- Inputs ----
def read_distance_cm(pot):
    raw = pot.read_u16()          # 0 to 65535 from the ADC
    return raw * 100 // 65535     # scale to 0 to 100 cm


last_state = {name: 1 for name in buttons}
last_press = {name: 0 for name in buttons}


def pressed(name, now):
    """True once per press: when the pin goes from 1 to 0, at most every 200 ms."""
    state = buttons[name].value()
    was = last_state[name]
    last_state[name] = state
    if was == 1 and state == 0 and time.ticks_diff(now, last_press[name]) > 200:
        last_press[name] = now
        return True
    return False


def zone(cm):
    """The pen and LED colour for a distance."""
    if cm < NEAR_CM:
        return RED, (255, 0, 0)
    if cm < MID_CM:
        return AMBER, (255, 100, 0)
    return GREEN, (0, 255, 0)


# ---- Drawing: every function takes the display first ----
def centre_text(display, text, y, scale):
    width = display.measure_text(text, scale)
    display.text(text, (WIDTH - width) // 2, y, WIDTH, scale)


def draw_header(display, page):
    display.set_pen(BAR)
    display.rectangle(0, 0, WIDTH, 20)
    display.set_pen(WHITE)
    display.text(PAGES[page], 4, 3, WIDTH, 2)
    display.text("{}/{}".format(page + 1, len(PAGES)), WIDTH - 40, 3, WIDTH, 2)


def draw_face_page(display, look, is_open, worried):
    eye_y = 60
    for eye_x in (WIDTH // 3, WIDTH * 2 // 3):
        if is_open:
            display.set_pen(WHITE)
            display.circle(eye_x, eye_y, 24)
            display.set_pen(BLACK)
            display.circle(eye_x + look * 2, eye_y, 10)
        else:
            display.set_pen(WHITE)
            display.rectangle(eye_x - 24, eye_y - 2, 48, 4)
    display.set_pen(WHITE)
    if worried:
        display.circle(WIDTH // 2, 104, 8)        # small "o" mouth
        display.set_pen(BG)
        display.circle(WIDTH // 2, 104, 4)
    else:
        display.circle(WIDTH // 2, 100, 16)       # a smile: a white circle...
        display.set_pen(BG)
        display.circle(WIDTH // 2, 94, 16)        # ...with its top covered up


def draw_distance_page(display, cm):
    pen, rgb = zone(cm)
    display.set_pen(WHITE)
    centre_text(display, "{} cm".format(cm), 36, 5)
    display.set_pen(GREY)
    display.rectangle(10, 90, WIDTH - 20, 28)     # empty gauge
    display.set_pen(pen)
    display.rectangle(10, 90, (WIDTH - 20) * cm // 100, 28)


def draw_stats_page(display, seconds, backlight_on):
    hours = seconds // 3600
    minutes = seconds // 60 % 60
    secs = seconds % 60
    display.set_pen(WHITE)
    display.text("Uptime  {}:{:02}:{:02}".format(hours, minutes, secs), 10, 34, WIDTH, 2)
    display.text("Battery {}%".format(BATTERY_PERCENT), 10, 58, WIDTH, 2)
    display.text("Near    {} cm".format(NEAR_CM), 10, 82, WIDTH, 2)
    display.text("Light   " + ("on" if backlight_on else "off"), 10, 106, WIDTH, 2)


# ---- Main loop ----
start = time.ticks_ms()
page = 0
backlight_on = True
blink_open = True
next_blink = time.ticks_add(start, random.randint(2000, 5000))
look = 0
next_glance = start

while True:
    now = time.ticks_ms()

    if pressed("A", now):
        page = (page - 1) % len(PAGES)            # previous page, wrapping round
    if pressed("B", now):
        page = (page + 1) % len(PAGES)            # next page
    if pressed("X", now):
        backlight_on = not backlight_on
        display.set_backlight(BACKLIGHT if backlight_on else 0)

    cm = read_distance_cm(pot)
    worried = cm < NEAR_CM
    pen, rgb = zone(cm)
    led.set_rgb(rgb[0] // 4, rgb[1] // 4, rgb[2] // 4)   # a quarter brightness is plenty

    if time.ticks_diff(now, next_blink) >= 0:
        blink_open = not blink_open
        next_blink = time.ticks_add(now, random.randint(2000, 5000) if blink_open else 150)

    if worried:
        look = 0
    elif time.ticks_diff(now, next_glance) >= 0:
        look = random.choice((-5, 0, 5))
        next_glance = time.ticks_add(now, 1500)

    display.set_pen(BG)
    display.clear()
    draw_header(display, page)
    if page == 0:
        draw_face_page(display, look, blink_open, worried)
    elif page == 1:
        draw_distance_page(display, cm)
    else:
        draw_stats_page(display, time.ticks_diff(now, start) // 1000, backlight_on)
    display.update()

    time.sleep_ms(30)
```

Things to notice:

- **Pens are made once**, at the top. Making pens in the loop is a bad habit, and in a palette mode it would fill the palette and stop the program (lesson 11).
- **Every position comes from `WIDTH` and `HEIGHT`**, so the layout adapts. To run it on a Pico Display Pack 2.0, change `DISPLAY_PICO_DISPLAY` to `DISPLAY_PICO_DISPLAY_2`. The 2.8 inch Pack is different: its RGB LED is on GP26, GP27 and GP28, which are all three of the Pico's ADC pins, so you'd have to give up either the LED or the knob.
- **`zone(cm)`** returns both a pen for the screen and an `(r, g, b)` for the LED, so the gauge and the LED can never disagree.
- **The LED runs at a quarter brightness.** Full brightness is dazzling up close and adds nothing.
- **The whole screen is redrawn every frame.** Over SPI a 240x135 frame is quick enough that we don't need lesson 6's "only redraw what changed" here, which keeps the code simpler.
- **`read_distance_cm()` and the blink and glance timers are exactly as in the mono project.** Only the drawing changed.

---

## Run it

1. Copy the program to the Pico as `main.py` (in Thonny: **File, Save as, Raspberry Pi Pico**).
2. Press the reset button on the Pico, or unplug and replug it. The face appears.
3. Turn the knob towards "near". The LED goes from green to amber to red, and below 20 cm the face stares straight ahead with a worried mouth.
4. Press **B** to see the gauge, **B** again for the stats, and **A** to go back. Press **X** to turn the backlight off and on.

> **Teachers**: Display Packs are the most expensive part of this course and the easiest to damage by pulling them off the Pico at an angle. Show the class how to lift them off evenly from both ends. A backlight left at full brightness in a dim room is tiring, so 0.5 or less is a good classroom default.

---

## Where next: a rotary menu

Three pages and two buttons is a simple menu. For more pages, a rotary encoder is much nicer to use. I built one in [Rotary Display Menu for Raspberry Pi Pico in MicroPython](https://www.youtube.com/watch?v=kgjmw6SsKMc), and the same idea of "a page number and a draw function per page" carries straight over.

---

## Try it Yourself

1. Use button **Y** (GP15) to change `NEAR_CM` between 10, 20 and 30, and show the new value on the Stats page.
2. Add a fourth page with a big clock made from the uptime.
3. Make the gauge flash when the distance is under 10 cm, by drawing it only on every other frame.
4. **Challenge:** switch to `PEN_P4` with a palette of exactly the colours you use. How many pens do you need, and how much RAM does it save? (Lesson 11 has the sums.)

---

## Common Issues

**Problem**: One press skips two pages.
**Solution**: Make sure each button is read through `pressed()`, and try raising the 200 ms gap.
**Why**: Without debouncing, contact bounce and a held button both count as many presses.

**Problem**: The text on the header runs off the edge.
**Solution**: Use a shorter page name or scale 1, and check with `measure_text()`.
**Why**: Scale 2 bitmap text is roughly 12 pixels per character.

**Problem**: The gauge stays green whatever the distance.
**Solution**: Check the potentiometer's wiper is on GP26 and its outer legs on 3V3 and GND.
**Why**: With the wiper disconnected the ADC floats and may sit at one value.

**Problem**: `ImportError: no module named 'picographics'` after the program worked yesterday.
**Solution**: Someone has flashed stock MicroPython onto the Pico. Flash Pimoroni's firmware again.
**Why**: PicoGraphics only exists in Pimoroni's firmware builds.

---

## Check your understanding

{% quiz %}
? Why does `pressed()` only report a change from 1 to 0?
- [ ] Because pressed buttons read 1
- [x] So a press counts once, however long the button is held
- [ ] To save power
> Reacting to the change, not the level, gives one page turn per press.

? How is the smile drawn?
- [ ] With an ellipse quadrant mask
- [x] A white circle with a background-coloured circle drawn over its top
- [ ] With a bitmap
> PicoGraphics has no quadrant mask, so we cover the top of a circle to leave a crescent.

? What do you change to run the project on a Pico Display Pack 2.0?
- [ ] Every position in the drawing functions
- [x] DISPLAY_PICO_DISPLAY to DISPLAY_PICO_DISPLAY_2
- [ ] The pen type
> All positions come from get_bounds(), so only the display constant changes. The 2.8 inch Pack's LED uses the ADC pins, which clashes with the knob.
{% endquiz %}
