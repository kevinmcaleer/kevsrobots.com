---
layout: lesson
title: Animation and Speed
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/06_animation_and_speed.jpg
date: 2026-12-09
previous: 05_icons_and_bitmaps.html
next: 07_the_sh1106_trap.html
description: The clear, draw, show loop, timing frames with ticks_ms, redrawing only
  what changed, a blinking eye state machine, scrolling, and looking after an OLED
  so it doesn't burn in
percent: 42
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

By the end of this lesson you will be able to animate a screen smoothly, measure how long each frame takes, make Robot Dash's eyes blink and follow a potentiometer, and protect an OLED from burn-in.

---

## The animation loop

Every animation on a framebuf screen is the same three steps, over and over:

1. **Clear** what's going to change (`fill(0)`, or `fill_rect(..., 0)` for just one part)
2. **Draw** the new frame into the buffer
3. **Show** it (`show()`)

Because the drawing happens in RAM and only `show()` touches the glass, you never see a half-drawn frame. That's free double buffering, and it's why framebuf animation doesn't flicker.

---

## How long does a frame take?

Guessing is no good. Measure. On MicroPython use `time.ticks_ms()` (or `time.ticks_us()` for very short things) and `time.ticks_diff()`. Don't subtract tick values directly: the counter wraps round, and `ticks_diff()` gets the answer right even when it does.

This box times 20 frames of the face, first clearing the whole screen and then clearing only the eye area:

{% capture snakie_code %}import framebuf
import time

W, H = 128, 64
fb = framebuf.FrameBuffer(bytearray(W * H // 8), W, H, framebuf.MONO_HLSB)


def draw_eye(display, cx, cy, look, is_open):
    if is_open:
        display.ellipse(cx, cy, 10, 8, 1, True)
        display.ellipse(cx + look, cy, 4, 4, 0, True)
    else:
        display.hline(cx - 10, cy, 21, 1)         # a closed eye is a line


def time_frames(clear_all):
    start = time.ticks_us()                       # microseconds: drawing is quick
    for frame in range(20):
        look = frame % 11 - 5                     # sweep -5 to +5
        if clear_all:
            fb.fill(0)
        else:
            fb.fill_rect(0, 6, 128, 20, 0)        # only the band the eyes live in
        draw_eye(fb, 40, 16, look, True)
        draw_eye(fb, 88, 16, look, True)
    return time.ticks_diff(time.ticks_us(), start) // 20


print("Clear everything:", time_frames(True), "microseconds per frame")
print("Clear eyes only: ", time_frames(False), "microseconds per frame")
{% endcapture %}
{% include snakie.html code=snakie_code name="frame_timer.py" view="code" %}

Your numbers depend on what's running the code: a browser is much faster than a Pico. On a real Pico, add `display.show()` inside the loop and you'll see the I2C transfer from lesson 2 (about 23 ms) dominates. The cheapest frame of all is the one you don't send: if nothing changed, skip `show()`.

---

## A blink is a state machine

Eyes don't blink on a fixed beat. They stay open for a few seconds, a random amount, then close for a moment. Two states and two timers:

```mermaid
stateDiagram-v2
    [*] --> Open
    Open --> Closed: open time is up (2 to 5 s, random)
    Closed --> Open: 150 ms later
```

The trick is **never to sleep** for the whole blink. Instead, remember when the next change is due and check the clock each time round the loop. That way the loop keeps running, so the eyes can still follow the potentiometer while they're waiting to blink. This box runs the state machine on a pretend clock so you can watch it:

{% capture snakie_code %}import random

OPEN, CLOSED = "open", "closed"
random.seed(4)                     # same "random" times each run, for the demo

state = OPEN
next_change = random.randint(2000, 5000)

for now in range(0, 12000, 50):    # a pretend clock: 12 s in 50 ms steps
    if now >= next_change:
        if state == OPEN:
            state = CLOSED
            next_change = now + 150
        else:
            state = OPEN
            next_change = now + random.randint(2000, 5000)
        print(now, "ms: eyes", state)
{% endcapture %}
{% include snakie.html code=snakie_code name="blink_states.py" view="code" %}

On the Pico we do the same with `time.ticks_ms()`, `time.ticks_add()` and `time.ticks_diff()` instead of plain numbers, so it keeps working when the tick counter wraps.

---

## Robot Dash progress: eyes that blink and look

Wire a 10k potentiometer: one outside leg to 3V3, the other to GND, and the middle leg (the wiper) to **GP26**. Then save this as `eyes.py` and run it with the OLED from lesson 3 connected:

```python
import random
import time
from machine import ADC, I2C, Pin
from ssd1306 import SSD1306_I2C

i2c = I2C(0, scl=Pin(5), sda=Pin(4), freq=400_000)
display = SSD1306_I2C(128, 64, i2c)
pot = ADC(26)                                   # wiper on GP26 (ADC0)

OPEN, CLOSED = 0, 1


def draw_eye(display, cx, cy, look, is_open):
    if is_open:
        display.ellipse(cx, cy, 10, 8, 1, True)
        display.ellipse(cx + look, cy, 4, 4, 0, True)
    else:
        display.hline(cx - 10, cy, 21, 1)


display.fill(0)
display.ellipse(64, 28, 12, 6, 1, False, 0b1100)   # the smile never changes
display.contrast(128)                              # half brightness: kinder to the OLED

state = OPEN
next_change = time.ticks_add(time.ticks_ms(), random.randint(2000, 5000))
last_drawn = None

while True:
    now = time.ticks_ms()
    if time.ticks_diff(now, next_change) >= 0:
        if state == OPEN:
            state = CLOSED
            next_change = time.ticks_add(now, 150)
        else:
            state = OPEN
            next_change = time.ticks_add(now, random.randint(2000, 5000))

    look = pot.read_u16() * 10 // 65535 - 5     # 0..65535 becomes -5..+5

    if (look, state) != last_drawn:             # only redraw when something changed
        display.fill_rect(0, 6, 128, 20, 0)     # clear the eye band only
        draw_eye(display, 40, 16, look, state == OPEN)
        draw_eye(display, 88, 16, look, state == OPEN)
        display.show()
        last_drawn = (look, state)

    time.sleep_ms(20)
```

Turn the knob and the eyes follow it. Every few seconds they blink. Notice the smile is drawn once, before the loop, and never cleared: `fill_rect` only wipes the band the eyes live in.

---

## Scrolling

`scroll(dx, dy)` moves everything already in the framebuffer. It's handy for a ticker along the bottom: scroll the strip left one pixel, draw the new column at the right-hand edge, `show()`. One catch: `scroll` moves the **whole** buffer, and the pixels it moves away from are left as they were, not cleared. To scroll just one strip, keep the strip in its own small framebuffer and `blit` it into place each frame.

---

## Looking after an OLED: burn-in

Each OLED pixel is a tiny organic LED, and it slowly gets dimmer the more it's lit. A pixel that shows the same thing for weeks ends up dimmer than its neighbours, and you see a faint ghost of the old picture. That's **burn-in**, and a status screen that never changes is the perfect way to get it.

- **Turn the brightness down.** `display.contrast(128)` or lower is plenty indoors and slows the wear.
- **Sleep when idle.** `display.poweroff()` blanks the panel but keeps your framebuffer. `display.poweron()` brings it back.
- **Move things now and then.** Shift the whole layout by one pixel every minute or so, so no pixel is lit all the time.
- **Don't fill the screen white.** Mostly-dark designs wear less and use less power. `invert(1)` is great for a flash of attention, not for all day.

> **Teachers**: an OLED left running a demo on a classroom shelf all term will burn in. Have the demo program call `poweroff()` after a few minutes with no change, or unplug the screens at the end of the lesson. And turn the contrast down for close-up work: a full-brightness OLED a few centimetres from your face is tiring to look at.

---

## Try it Yourself

1. In `eyes.py`, change the open time to 1 to 2 seconds. Does the robot look nervous?
2. Make the robot "wink": close only the left eye on every third blink.
3. Add a burn-in guard: if the potentiometer hasn't moved for 60 seconds, call `display.poweroff()`, and call `display.poweron()` as soon as it moves again.
4. **Challenge:** add a ticker along the bottom 8 pixels that scrolls "ROBOT DASH " forever, using a small framebuffer for the strip and `blit` to place it.

---

## Common Issues

**Problem**: The animation flickers.
**Solution**: Call `show()` once per frame, after all the drawing, never in between.
**Why**: Each `show()` puts the buffer on the glass. Calling it half-way through shows a half-drawn frame.

**Problem**: The eyes freeze while the robot blinks.
**Solution**: Don't `sleep()` for the length of the blink. Store when the next change is due and check `ticks_diff()` each time round the loop.
**Why**: A long sleep stops the whole loop, including reading the knob.

**Problem**: Bits of old eyes are left behind as they move.
**Solution**: Clear the area with `fill_rect(..., 0)` before drawing the new eyes, and make the area big enough to cover the old ones.
**Why**: framebuf only changes the pixels you draw. Nothing gets rubbed out unless you rub it out.

**Problem**: The pupils jitter by one pixel when the knob is still.
**Solution**: Average a few readings, or only redraw when `look` changes by 2 or more.
**Why**: ADC readings have a little noise, and right on a boundary that flips the rounded value.

---

## Check your understanding

{% quiz %}
? Why use `time.ticks_diff(now, start)` instead of `now - start`?
- [ ] It's more accurate
- [x] It still gives the right answer when the tick counter wraps round
- [ ] Subtraction doesn't work in MicroPython
> The tick counter rolls over to zero eventually. ticks_diff() handles that, plain subtraction doesn't.

? What is the cheapest frame to draw?
- [ ] One drawn with fill_rect instead of fill
- [x] The one you don't send because nothing changed
- [ ] One drawn with text only
> Skipping show() when nothing has changed saves the whole bus transfer.

? Which of these helps prevent OLED burn-in?
- [ ] invert(1) all the time
- [ ] contrast(255)
- [x] Moving the layout by a pixel now and then
> Burn-in comes from the same pixels being lit for a long time. Moving the picture spreads the wear.

? What does `display.poweroff()` do to your picture?
- [ ] Deletes the framebuffer
- [x] Blanks the panel but keeps the framebuffer, so poweron() brings it back
- [ ] Resets the Pico
> It switches the panel off. Your drawing stays in the Pico's RAM.
{% endquiz %}
