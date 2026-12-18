---
layout: lesson
title: Timing an Echo with wait and the jmp Pin
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/09_wait_and_the_jmp_pin.jpg
date: 2026-12-09
previous: 08_in_push_and_the_rx_fifo.html
next: 10_autopull_and_neopixels.html
description: Measure an HC-SR04 ultrasonic echo to the microsecond with wait, jmp(pin)
  and a counting loop, and read the distance in Python
percent: 60
duration: 7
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

By the end of this lesson you will be able to time a pulse to the microsecond with `wait()`, `jmp(pin)` and a counting loop, and turn an HC-SR04 echo into a distance in Python.

---

## How the HC-SR04 works

The HC-SR04 is the classic robot distance sensor. Send a 10 µs pulse to its **Trig** pin and it chirps ultrasound. When the echo comes back, it holds its **Echo** pin high for as long as the sound took to get there and back. Sound travels about 1 cm in 29 µs, so there and back is about **58 µs per centimetre**.

```mermaid
sequenceDiagram
    participant PY as Python
    participant SM as State machine
    participant S as HC-SR04
    PY->>SM: put(TIMEOUT)
    SM->>S: Trig high for 10 µs
    S-->>SM: Echo goes high
    Note over SM: count down 1 every 2 µs
    S-->>SM: Echo goes low
    SM->>PY: push(what's left of the count)
    Note over PY: (TIMEOUT - left) × 2 µs ÷ 58 = cm
```

Timing that echo from Python is wobbly, as we saw in lesson 1. A state machine can count it to the microsecond.

---

## Wiring, and a warning

| HC-SR04 | Pico |
|---|---|
| VCC | VBUS (5 V) |
| Trig | GP3 |
| Echo | GP2, **through a divider** |
| GND | GND |
{:class="table table-single"}

The HC-SR04 runs on 5 V and its Echo pin outputs 5 V. Pico pins are 3.3 V. Connect Echo to GP2 through a **1 kilohm** resistor, and add a **2 kilohm** resistor from GP2 to GND. That divides 5 V down to about 3.3 V. The **HC-SR04P** is a 3.3 V version that can run from 3V3 and needs no divider.

> **Teachers**: check the divider on every bench before anyone powers up. A 5 V echo straight into a Pico pin can damage it. The HC-SR04P avoids the problem entirely and costs about the same.

---

## The echo timer

```python
import rp2
from machine import Pin
from time import sleep, sleep_ms

TIMEOUT = 15000                # count limit: 30 ms of echo, about 5 m


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def echo_timer():
    pull()                     # wait until Python asks for a reading
    mov(x, osr)                # X = the timeout count
    set(pins, 1)       [9]     # trigger pulse: 10 cycles = 10 us at 1 MHz
    set(pins, 0)
    wait(1, pin, 0)            # wait for the echo to start
    label("high")
    jmp(pin, "still_high")     # echo still high?
    jmp("done")                # no: it has ended
    label("still_high")
    jmp(x_dec, "high")         # count down, 2 cycles (2 us) a trip
    label("done")
    mov(isr, x)                # what's left of the count
    push()                     # send it to Python


sm = rp2.StateMachine(0, echo_timer, freq=1_000_000,
                      set_base=Pin(3), in_base=Pin(2), jmp_pin=Pin(2))
sm.active(1)


def distance_cm():
    sm.put(TIMEOUT)            # start a reading
    for ms in range(50):       # the answer comes within 50 ms
        if sm.rx_fifo():
            left = sm.get()
            echo_us = (TIMEOUT - left) * 2
            return echo_us / 58
        sleep_ms(1)
    sm.restart()               # no echo at all: start the program again
    return None


for i in range(10):
    d = distance_cm()
    if d is None:
        print("No echo")
    else:
        print("Distance:", round(d, 1), "cm")
    sleep(0.2)
```

At 1 MHz, one cycle is exactly 1 µs, which makes the maths easy.

- **`pull()` then `mov(x, osr)`** loads the timeout from Python into X. `set()` could only give us 31, but a pulled word can be any 32-bit number
- **`set(pins, 1) [9]`** holds Trig high for 10 cycles: 10 µs
- **`wait(1, pin, 0)`** waits for Echo to go high
- **The loop** is two instructions. `jmp(pin, "still_high")` jumps if the **jmp pin** is high. The jmp pin is chosen with `jmp_pin=Pin(2)`, separately from `in_base`, though here both are the echo pin. While the echo is high, `jmp(x_dec, "high")` takes one off X. So each trip is 2 cycles, 2 µs
- When Echo goes low, `jmp("done")` leaves the loop. If X runs out first, the loop ends anyway, so a missing echo can't trap it
- **`mov(isr, x)` and `push()`** send what's left of X to Python

Python works out the echo time as `(TIMEOUT - left) × 2` µs, and divides by 58 for centimetres. If no reading arrives within 50 ms, perhaps because the sensor isn't connected, the state machine is stuck at `wait()`, so `sm.restart()` sends it back to the start.

---

## A pretend echo in the workbench

The workbench has no sensor, so you make the echo by tapping GP2. Step through it and press the green **Put 0x3A98** (that's 15,000, your `TIMEOUT`). Step until it says *Waiting for GP2 to go high*, press the green **Set GP2 high**, press **Step 8** a few times, then tap GP2 low again and step on.

![The echo timer after a 40 µs pretend echo: GP3 shows the 10 µs trigger, GP2 the echo, and the RX FIFO holds 14980](/learn/snakie_pio/assets/echo_timer.jpg){:class="img-fluid w-100"}

Here the echo lasted 40 cycles, so X went down by 20 and the program pushed 14,980. Python would work out (15,000 - 14,980) × 2 = 40 µs, which is 0.7 cm. Drag across the high part of GP2 on the timing diagram to check the 40 µs yourself.

---

## On a real Pico

Wire the sensor (with the divider) and run the program. Move your hand towards it and away. You should see steady readings, within a centimetre or so, from about 2 cm to 4 m.

---

## Try it Yourself

1. **Longer echo:** in the workbench, hold GP2 high for 116 cycles. What does Python's maths say the distance is?
2. **Faster counting:** run at 2 MHz instead. What changes in the Python maths?
3. **Never-ending echo:** tap GP2 high and leave it. Run, and watch what happens when X reaches 0.
4. **Challenge:** report the distance in millimetres with no floating point at all: work out the integer maths.

---

## Common Issues

**Problem**: It always prints "No echo".
**Solution**: Check Trig is on GP3 and Echo on GP2, the divider, and that VCC has 5 V.
**Why**: With no echo, the state machine waits at `wait(1, pin, 0)` until Python restarts it.

**Problem**: Readings are about twice what you expect, or half.
**Solution**: Check the `* 2` in Python matches the cycles per trip, and `freq=1_000_000`.
**Why**: The loop is 2 cycles a trip. Change the loop or the clock, and the maths must change too.

**Problem**: Readings jump about near walls or soft things.
**Solution**: Point the sensor at a flat, hard surface to test.
**Why**: That's the sound, not the timing. Soft surfaces absorb ultrasound and angled ones bounce it away.

---

## Check your understanding

{% quiz %}
? Which pin does `jmp(pin, "still_high")` test?
- [ ] The first in pin
- [x] The jmp pin, set with `jmp_pin=`
- [ ] The first set pin
> The jmp pin is set separately. Here it's the same GPIO as `in_base`.

? At 1 MHz, how long is the trigger pulse from `set(pins, 1) [9]`?
- [ ] 9 µs
- [x] 10 µs
- [ ] 1 µs
> One cycle for the set plus nine delay cycles: ten cycles, ten microseconds.

? Why do we use `pull()` and `mov(x, osr)` instead of `set(x, ...)` for the timeout?
- [x] `set()` can only load 0 to 31
- [ ] `set()` is slower
- [ ] `mov()` counts down by itself
> A pulled word can be any 32-bit number.

? Why does the HC-SR04's Echo pin need a resistor divider?
- [ ] To slow the echo down
- [x] It outputs 5 V, and Pico pins are 3.3 V
- [ ] PIO can't read pins without one
> 1 kilohm and 2 kilohm divide 5 V to about 3.3 V. The HC-SR04P runs on 3.3 V and doesn't need one.
{% endquiz %}
