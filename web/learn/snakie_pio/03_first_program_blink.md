---
layout: lesson
title: Your First PIO Program
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/03_first_program_blink.jpg
date: 2026-12-09
previous: 02_meet_the_workbench.html
next: 04_loops_with_x_and_y.html
description: Write a PIO program with set, nop, delays and wrap, load it onto a state
  machine, and work out its timing
percent: 24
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

By the end of this lesson you will be able to write a PIO program that sets a pin with exact timing, load it onto a state machine, and work out how long each part takes.

---

## A robot beacon

Our first program is a beacon for the top of a robot: a short flash, then a longer dark gap, over and over, with timing that never drifts. Wire an LED and a 220 ohm resistor from GP15 to GND, or just step it in the workbench.

```python
import rp2
from machine import Pin
from time import sleep


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def beacon():
    wrap_target()
    set(pins, 1)   [31]   # flash: on for 32 cycles
    set(pins, 0)   [31]   # off for 32 cycles...
    nop()          [31]   # ...and 32 more...
    nop()          [31]
    nop()          [31]
    nop()          [31]
    nop()          [31]
    nop()          [31]   # 224 cycles off in all
    wrap()


sm = rp2.StateMachine(0, beacon, freq=2000, set_base=Pin(15))
sm.active(1)
sleep(5)
sm.active(0)
```

Open it in Snakie and press **Step through it**. The chip says *8 of 32 instructions*.

---

## Reading it line by line

**`@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)`** turns the function below it into a PIO program. MicroPython runs the function once to *assemble* it: each call like `set(...)` adds one instruction. `set_init` says this program uses one pin with `set()`, and that it should start as an output, low.

**`set(pins, 1)`** puts the number 1 on the set pins: GP15 goes high. `set()` can also put a number into X or Y, as you'll see next lesson. The number must be 0 to 31.

**`[31]`** is a **delay**. After the instruction runs, the state machine waits 31 more cycles before the next one. So `set(pins, 1) [31]` takes 32 cycles in all. Any instruction can have a delay of 0 to 31.

**`nop()`** does nothing. With a delay, it's how you wait.

**`wrap_target()` and `wrap()`** mark the loop. When the machine reaches the instruction before `wrap()`, it jumps straight back to `wrap_target()`, and the jump costs no time at all. If you leave them out, MicroPython wraps from the last instruction back to the first anyway, so a PIO program always loops.

**`rp2.StateMachine(0, beacon, freq=2000, set_base=Pin(15))`** loads the program onto state machine 0, runs it at 2,000 cycles a second, and makes GP15 the first set pin. **`sm.active(1)`** starts it. Python then sleeps for five seconds, but the beacon keeps flashing because it isn't Python doing it.

---

## Every cycle counts

Here's the rule that makes PIO timing easy: **every instruction takes one cycle, plus its delay.** Nothing else adds time.

So for the beacon:

- On: `set(pins, 1) [31]` = 32 cycles
- Off: `set(pins, 0) [31]` plus six `nop() [31]` = 7 × 32 = 224 cycles
- One flash and gap: 256 cycles

At 2,000 cycles a second, one cycle is 0.5 ms, so the flash lasts 16 ms and the beacon repeats every 128 ms, about 8 times a second. Step through it and watch the cycle counter: GP15 goes high on cycle 1 and low on cycle 33.

Try the numbers yourself:

{% include pio_clock.html freq="2000" cycles="256" %}

---

## How slow can it go?

A state machine's clock is the chip's system clock divided by a number from 1 to 65,536. The MicroPython docs give the slowest you can ask for on a Pico at its normal 125 MHz: **1,908 Hz**. A Pico 2 runs at 150 MHz, so its slowest is about 2,289 Hz. Ask for less and `StateMachine()` raises an error.

That's why the examples here use 2,000 Hz. To make something slower, don't lower the clock: add delays, or a counting loop, which is the next lesson.

---

## On a real Pico

Connect your Pico in Snakie and press **Run**. The LED on GP15 flashes for five seconds, then stops when Python calls `sm.active(0)`. Try adding `print("Python is free!")` in a loop instead of `sleep(5)`. The beacon doesn't stutter while Python prints.

---

## Try it Yourself

1. **Slow beacon:** change `freq=2000` to `freq=4000`. Predict how long the flash lasts, then check it in the workbench.
2. **Double flash:** change the program so it flashes twice, quickly, then stays dark. Keep it under 32 instructions.
3. **Challenge:** make the flash exactly 10 ms long and the whole pattern repeat every 100 ms. Use the calculator to pick a frequency and delays.

---

## Common Issues

**Problem**: The LED never lights, but the workbench looks fine.
**Solution**: Check `set_base=Pin(15)` matches the pin your LED is on, and that the LED's long leg goes to the pin.
**Why**: The program only knows "the first set pin". `set_base` decides which GPIO that is.

**Problem**: `ValueError` when you create the state machine.
**Solution**: Use a frequency of at least 1,908 Hz on a Pico (about 2,289 Hz on a Pico 2).
**Why**: The clock divider can't divide the system clock by more than 65,536.

**Problem**: You leave out `set_init` and nothing happens.
**Solution**: Keep `set_init=rp2.PIO.OUT_LOW` in the decorator.
**Why**: `set_init` tells the state machine how many set pins it has. With none, `set(pins, 1)` has no pins to set. The workbench shows this: its Pins section says the program uses no pins.

---

## Check your understanding

{% quiz %}
? How many cycles does `nop() [31]` take?
- [ ] 31
- [x] 32
- [ ] 1
> One cycle for the instruction, plus 31 cycles of delay.

? A program runs at 2,000 Hz. How long is one cycle?
- [x] 0.5 ms
- [ ] 2 ms
- [ ] 0.5 µs
> 1 divided by 2,000 is 0.0005 seconds.

? What does `wrap()` do?
- [ ] Stops the program
- [x] Jumps back to `wrap_target()` with no extra cycle
- [ ] Waits for Python
> It closes the loop for free. Without it, the program still loops from the end to the start.

? What does `set_base=Pin(15)` mean?
- [ ] The program can only use GP15 and nothing else, ever
- [x] GP15 is the first pin that `set(pins, ...)` drives
- [ ] GP15 starts high
> The program says "pins"; `set_base` says which GPIO those are.
{% endquiz %}
