---
layout: lesson
title: Autopull and a NeoPixel Driver
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/10_autopull_and_neopixels.jpg
date: 2026-12-09
previous: 09_wait_and_the_jmp_pin.html
next: 11_irq_talking_to_python.html
description: Use autopull, shift thresholds and side-set to drive WS2812 NeoPixels
  with pulses timed to the nanosecond
percent: 66
duration: 6
quiz_total: 52
date_updated: 2026-12-09
navigation:
- name: PIO on the Pico - Step Through It in Snakie
- content:
  - section: Introduction
    content:
    - name: PIO on the Pico - Step Through It in Snakie
      link: 00_intro.html
    - name: What is PIO?
      link: 01_what_is_pio.html
    - name: Meet the PIO Workbench
      link: 02_meet_the_workbench.html
  - section: Pins and Time
    content:
    - name: Your First PIO Program
      link: 03_first_program_blink.html
    - name: Loops with X and Y
      link: 04_loops_with_x_and_y.html
    - name: The Timing Diagram
      link: 05_the_timing_diagram.html
  - section: Data In and Out
    content:
    - name: Sending Data with pull and out
      link: 06_pull_and_out.html
    - name: Side-set and a Serial Transmitter
      link: 07_side_set_serial.html
    - name: Getting Data Back with in, push and mov
      link: 08_in_push_and_the_rx_fifo.html
    - name: Timing an Echo with wait and the jmp Pin
      link: 09_wait_and_the_jmp_pin.html
    - name: Autopull and a NeoPixel Driver
      link: 10_autopull_and_neopixels.html
    - name: IRQ Flags - Telling Python Something Happened
      link: 11_irq_talking_to_python.html
  - section: Working Like a Pro
    content:
    - name: Debugging PIO
      link: 12_debugging_pio.html
    - name: When to Use PIO
      link: 13_when_to_use_pio.html
  - section: Project
    content:
    - name: 'Project: A PIO Robot Bumper'
      link: 14_project_pio_bumper.html
    - name: Summary and What's Next
      link: 15_summary.html
---


![Course Cover Image]({{page.cover}}){:class="cover"}

---

By the end of this lesson you will be able to use autopull and a shift threshold to stream data through a state machine, and drive a strip of WS2812 NeoPixels with pulses timed to a fraction of a microsecond.

---

## How a NeoPixel reads a bit

A WS2812 NeoPixel gets its colour as 24 bits, green first, then red, then blue, 8 bits each. Each bit is one pulse, 1.25 µs long, and the pixel tells 0 from 1 by **how long the pulse stays high**:

| Bit | High for | Low for |
|---|---|---|
| 0 | about 0.4 µs | about 0.85 µs |
| 1 | about 0.8 µs | about 0.45 µs |
{:class="table table-single"}

Then, after the last pixel, the line has to stay low for at least 50 µs, and the strip shows the new colours. That's timing no Python loop could manage.

---

## The program

This is the WS2812 driver from the MicroPython examples, and Snakie's **NeoPixels** example:

```python
import rp2
from machine import Pin
from time import sleep

NUM_LEDS = 8


@rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW,
             out_shiftdir=rp2.PIO.SHIFT_LEFT,
             autopull=True, pull_thresh=24)
def ws2812():
    T1 = 2
    T2 = 5
    T3 = 3
    wrap_target()
    label("bitloop")
    out(x, 1)               .side(0)    [T3 - 1]   # next bit into X, pin low
    jmp(not_x, "do_zero")   .side(1)    [T1 - 1]   # pin high
    jmp("bitloop")          .side(1)    [T2 - 1]   # a 1: stay high
    label("do_zero")
    nop()                   .side(0)    [T2 - 1]   # a 0: go low early
    wrap()


# 10 cycles per bit at 8 MHz = 800 kHz, the WS2812 speed.
sm = rp2.StateMachine(0, ws2812, freq=8_000_000, sideset_base=Pin(22))
sm.active(1)


def show(colours):
    for colour in colours:
        sm.put(colour, 8)      # 24 colour bits to the top of the word


RED = 0x002000                 # colours are 0xGGRRBB, kept dim
GREEN = 0x200000
BLUE = 0x000020
OFF = 0

for step in range(NUM_LEDS * 3):
    frame = [OFF] * NUM_LEDS
    frame[step % NUM_LEDS] = [RED, GREEN, BLUE][step // NUM_LEDS]
    show(frame)                # one light runs along the strip
    sleep(0.1)
show([OFF] * NUM_LEDS)
```

`T1`, `T2` and `T3` are ordinary Python numbers. MicroPython works out `T3 - 1` and the others while it assembles the program, so they cost nothing at run time.

---

## Counting the nanoseconds

At 8 MHz one cycle is 125 ns. Every instruction here uses side-set, so the pin level is part of each instruction:

- `out(x, 1) .side(0) [2]`: pin **low** for 3 cycles while the next bit goes into X
- `jmp(not_x, "do_zero") .side(1) [1]`: pin **high** for 2 cycles, then jump if the bit was 0
- A **1** goes on to `jmp("bitloop") .side(1) [4]`: **high** for 5 more cycles. High 7 cycles (875 ns), low 3 (375 ns)
- A **0** jumps to `nop() .side(0) [4]`: **low** for 5 cycles. High 2 cycles (250 ns), low 8 (1 µs)

Either way, a bit is exactly 10 cycles: 1.25 µs, 800,000 bits a second.

{% include pio_clock.html freq="8000000" cycles="10" %}

---

## Autopull and the threshold

There's no `pull()` in the program. Instead, the decorator says **`autopull=True, pull_thresh=24`**: whenever 24 bits have been shifted out of the OSR, the state machine refills it from the TX FIFO by itself, as part of the next `out()`. That's what keeps the bits flowing with no gap between pixels.

**`out_shiftdir=rp2.PIO.SHIFT_LEFT`** sends the highest bit first. A 32-bit word has room for 32 bits but a colour is 24, so Python's `sm.put(colour, 8)` shifts the colour 8 places left, to the top of the word, where `out()` starts. `0x002000` (dim red) goes in as `0x00200000`.

When Python stops putting colours, the FIFO runs dry and the machine waits at `out(x, 1) .side(0)`, with the pin low. That low is the 50 µs "show it" signal the strip needs.

---

## Stepping it

Step through it and press the green **Put** button. The workbench offers the first colour your code puts, already shifted. Press **Step 8** a dozen times and look at the timing diagram:

![The NeoPixel driver in the workbench: short high pulses for 0 bits, then long ones for 1 bits, with the OSR counting bits sent](/learn/snakie_pio/assets/neopixel.jpg){:class="img-fluid w-100"}

You can see short pulses (zeros) and long pulses (ones), and the OSR's *bits sent* count heading for 24. Drag across one pulse to measure its high time.

---

## On a real Pico

Connect the strip's **5V** to VBUS, **GND** to GND and **DIN** to GP22. Run the program and a single light runs along the strip three times: red, then green, then blue.

> **Teachers**: eight NeoPixels at full white can draw nearly half an amp, which is about the limit for a laptop USB port. Keep colours dim (values like 0x20, as here) in class, and never power long strips from the Pico.

---

## Try it Yourself

1. **Read a colour off the diagram:** put `0x800000` (green 0x80) in the workbench. Which pulse is long?
2. **Rainbow:** fill the strip with eight different colours at once.
3. **Wrong order:** change `out_shiftdir` to `SHIFT_RIGHT` (and drop the `8` from `put`). Predict what goes wrong, then check it.
4. **Challenge:** make a brightness function that scales any colour by a percentage before it's put.

---

## Common Issues

**Problem**: The colours are mixed up: red shows as green.
**Solution**: Build colours as 0xGGRRBB.
**Why**: WS2812 pixels take green first. Some other pixels (such as SK6812 RGBW) take four bytes, and need `pull_thresh=32`.

**Problem**: Only the first pixel lights, or the colours are random.
**Solution**: Check `freq=8_000_000` and `sm.put(colour, 8)`.
**Why**: The wrong clock breaks the pulse lengths; forgetting the shift sends the wrong 24 bits.

**Problem**: The strip flickers or does nothing on long wires.
**Solution**: Keep the data wire short, join the grounds, and add a 330 ohm resistor in series with DIN.
**Why**: The strip expects data close to its 5 V supply, and long wires turn sharp 3.3 V pulses into mush.

---

## Check your understanding

{% quiz %}
? What does `autopull=True, pull_thresh=24` do?
- [x] Refills the OSR from the TX FIFO by itself after every 24 bits
- [ ] Pulls 24 words at once
- [ ] Waits 24 cycles before each pull
> No `pull()` is needed, and there's no gap between pixels.

? Why does Python call `sm.put(colour, 8)`?
- [ ] To send 8 pixels at once
- [x] To shift the 24 colour bits to the top of the 32-bit word
- [ ] To set the brightness to 8
> With `SHIFT_LEFT`, `out()` takes bits from the top of the word first.

? How does the program make a 1 bit different from a 0 bit?
- [ ] It sends a 1 twice
- [x] It keeps the pin high for longer: 7 cycles instead of 2
- [ ] It uses a different pin
> Same 10-cycle bit, different high time.
{% endquiz %}
