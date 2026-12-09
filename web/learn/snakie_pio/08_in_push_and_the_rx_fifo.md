---
layout: lesson
title: Getting Data Back with in, push and mov
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/08_in_push_and_the_rx_fifo.jpg
date: 2026-12-09
previous: 07_side_set_serial.html
next: 09_wait_and_the_jmp_pin.html
description: Read pins with wait and in, build a value with mov, send it to Python
  with push, and take it with get, in a press counter that never misses
percent: 54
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

By the end of this lesson you will be able to send values from a state machine back to Python through the RX FIFO, use `wait()`, `mov()` and `push()`, and read input pins in the workbench.

---

## A bumper that never misses a bump

Our robot has a bump switch on the front. If Python checks it in a loop, a quick bump while Python is busy (printing, driving motors, sleeping) is simply missed. Let's give the switch its own state machine that counts every press and reports the count, so Python can check whenever it likes.

Wire a push button (or a microswitch) from **GP14 to GND**. The Pico's pull-up resistor holds GP14 high, and pressing pulls it low.

```python
import rp2
from machine import Pin
from time import sleep


@rp2.asm_pio(fifo_join=rp2.PIO.JOIN_RX)
def press_counter():
    mov(x, invert(null))       # X = 0xFFFFFFFF, we count down from here
    wrap_target()
    wait(0, pin, 0)            # wait for a press (the pin goes low)
    jmp(x_dec, "pressed")      # X goes down by one
    label("pressed")
    mov(isr, invert(x))        # flip it back: 1, 2, 3...
    push(noblock)      [31]    # send it to Python, never wait for Python
    wait(1, pin, 0)    [31]    # wait for release, then ignore bounces
    wrap()


sm = rp2.StateMachine(0, press_counter, freq=2000, in_base=Pin(14, Pin.IN, Pin.PULL_UP))
sm.active(1)

presses = 0
for i in range(20):
    while sm.rx_fifo():
        presses = sm.get()
    print("Presses so far:", presses)
    sleep(0.5)
sm.active(0)
```

---

## The new pieces

**`wait(0, pin, 0)`** stops the state machine until in pin 0 reads 0. "In pin 0" means `in_base`, here GP14. `wait(1, pin, 0)` waits for it to read 1. (`wait(0, gpio, 14)` would name GP14 directly instead of counting from `in_base`.)

**`mov(dest, source)`** copies one register into another in one cycle. `null` is a source that's always zero, and `invert()` flips every bit, so `mov(x, invert(null))` sets X to 0xFFFFFFFF, the biggest 32-bit number. Remember, PIO can't count up. So we count *down* from 0xFFFFFFFF, and `invert(x)` turns 0xFFFFFFFE back into 1, 0xFFFFFFFD into 2, and so on.

**`jmp(x_dec, "pressed")`** with the label straight after it is a trick: wherever it jumps, it lands on the next instruction. We only want the "X goes down by one" part.

**The ISR** (input shift register) collects bits on their way back to Python. `mov(isr, ...)` fills it in one go.

**`push(noblock)`** sends the ISR to the **RX FIFO**. Plain `push()` waits if the FIFO is full; `noblock` never waits, so the counter can't be held up by a slow Python program.

**`fifo_join=rp2.PIO.JOIN_RX`** joins the two four-word FIFOs into one eight-word RX FIFO. This program never uses the TX FIFO, so we may as well have the room.

**`sm.rx_fifo()`** (Python) says how many words are waiting, and **`sm.get()`** takes the oldest one. Python reads every waiting value and keeps the last, the newest count.

There's one more way into the ISR, **`in_()`**. `in_(pins, 2)` shifts two pins' levels into the ISR, and `in_(x, 8)` shifts in the low 8 bits of X. You'll use it to sample sensors, and to pick bits apart.

---

## Debouncing for free

Switches bounce: one press can look like several fast presses for a few milliseconds. The `[31]` delays fix that. At 2,000 Hz, 32 cycles is 16 ms. After a press the machine ignores the pin for 16 ms, and after the release it ignores it for another 16 ms, so the bounces never get counted.

---

## Tapping pins in the workbench

An input pin's level comes from the outside world, so in the workbench **you** are the outside world. Input pins have a dashed edge. Tap one to change its level.

The workbench doesn't model the pull-up resistor, so GP14 starts at 0, which looks like a press. **Tap GP14 once first** to make it 1 (released). Then step, tap it to 0 (press), step a few cycles and watch the count arrive in the RX FIFO.

![The press counter after one press: GP14 is an input, X counts down from 0xFFFFFFFF and the RX FIFO holds 0x01](/learn/snakie_pio/assets/press_counter.jpg){:class="img-fluid w-100"}

When the machine is stuck at a `wait()`, the green button says *Set GP14 low* (or high), and **Take** beside the RX FIFO does what `sm.get()` does.

---

## On a real Pico

Run it and press the button as fast as you can, as many times as you like. Python prints the total every half second, and it's right even though Python spends nearly all its time asleep.

---

## Try it Yourself

1. **Count releases** instead of presses by swapping the two `wait()` instructions round. Step it in the workbench first.
2. **Longer debounce:** at 2,000 Hz, how many delay cycles make 30 ms? Can you fit them in one instruction?
3. **Challenge:** use `in_(pins, 2)` and `push()` to report the levels of two bump switches (GP14 and GP15) every time either one changes. Hint: `wait()` can only watch one pin, so sample both in a loop and compare with X.

---

## Common Issues

**Problem**: The count goes up by one straight away in the workbench.
**Solution**: Tap GP14 to 1 before you start stepping.
**Why**: The workbench doesn't model the pull-up, so the pin starts low, which the program reads as a press.

**Problem**: One press counts as two or three.
**Solution**: Keep the delays on the `push` and the second `wait`, or make them longer.
**Why**: Without them, the program counts the switch's bounces.

**Problem**: `sm.get()` freezes Python.
**Solution**: Only call `sm.get()` when `sm.rx_fifo()` is more than 0.
**Why**: `get()` waits for a value, and the counter only sends one when the button is pressed.

---

## Check your understanding

{% quiz %}
? What does `wait(0, pin, 0)` wait for?
- [x] The first in pin (`in_base`) to read 0
- [ ] GP0 to read 0
- [ ] Zero cycles
> `pin` counts from `in_base`. `gpio` would name a GPIO directly.

? Why does the program count down from 0xFFFFFFFF?
- [ ] It's faster than counting up
- [x] PIO has no add instruction, but `x_dec` can take one off
- [ ] Python can only read big numbers
> `mov(isr, invert(x))` turns the count-down back into 1, 2, 3...

? What does `push(noblock)` do when the RX FIFO is full?
- [ ] Waits until Python takes a value
- [x] Carries on without waiting
- [ ] Clears the FIFO
> The counter never waits for Python. Plain `push()` would wait.

? What does `fifo_join=rp2.PIO.JOIN_RX` give you?
- [x] One eight-word RX FIFO, and no TX FIFO
- [ ] Two RX FIFOs
- [ ] A faster clock
> Join the FIFOs when a program only sends data one way.
{% endquiz %}
