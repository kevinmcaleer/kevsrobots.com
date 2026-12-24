---
layout: lesson
title: The Timing Diagram
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/05_the_timing_diagram.jpg
date: 2026-12-09
previous: 04_loops_with_x_and_y.html
next: 06_pull_and_out.html
description: Read, rewind and measure the workbench's timing diagram, and export it
  as VCD for PulseView or GTKWave
percent: 36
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

By the end of this lesson you will be able to read the workbench's timing diagram, go back to any earlier cycle, measure a pulse by dragging, and save the diagram as a VCD file.

---

## The fastest wave you'll ever write

This is the shortest useful PIO program there is: two instructions that make a square wave.

```python
import rp2
from machine import Pin


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def square():
    wrap_target()
    set(pins, 1)   # high for one cycle
    set(pins, 0)   # low for one cycle
    wrap()


sm = rp2.StateMachine(0, square, freq=2_000_000, set_base=Pin(15))
sm.active(1)
```

Each instruction takes one cycle and `wrap()` costs nothing, so one wave is two cycles. At 2 MHz that's a **1 MHz** square wave, high for exactly 0.5 µs and low for exactly 0.5 µs, every time. Python can't come close. A square wave like this is also exactly what a stepper motor driver's STEP pin wants, one step per pulse.

This is Snakie's **square wave** example, so you can also open it from the command palette.

---

## Reading the diagram

Press **Step 8** a few times and look at the right-hand side of the PIO tab.

- **Pin rows** (here GP15) show each pin's level over time: up is high, down is low
- **X** shows the X register's value as a band, with the value written in it when there's room
- **PC** shows which instruction ran in each cycle, by name: `set`, `nop`, `jmp`...
- **Cycles** run along the bottom. The bright line is *now*. Everything to its right is the future, still waiting to be drawn

---

## Going back in time

Click anywhere on the diagram. The workbench jumps back to that cycle: the editor highlights the instruction that was about to run then, the registers show their values then, and the sentence starts with *Cycle 9 of 24*. A **Back to now** button takes you to the latest cycle.

This is how you answer "what was X when the pin went low?" without stepping the whole program again. The workbench keeps the last 20,000 cycles.

If you change something while you're back in time, such as putting a value in the TX FIFO or changing a pin, the cycles after it are thrown away and the machine carries on from your change.

---

## Measuring

Now **drag** across the diagram. A box shows how many cycles you've covered, how long that is at this clock, and the frequency it would be if it repeated.

![Dragging across 24 cycles of the 1 MHz square wave: the box reads 24 cycles, 12.0 µs, 83.3 kHz](/learn/snakie_pio/assets/measure.jpg){:class="img-fluid w-100"}

Drag across exactly one wave, from one rising edge to the next, and it reads **2 cycles · 1.00 µs · 1 MHz**. That's the measurement you'd make with an oscilloscope, without one.

---

## Copy as VCD

Under the diagram, **Copy as VCD** copies the whole diagram to the clipboard in VCD (Value Change Dump) format. Paste it into a text file ending `.vcd` and open it in [PulseView](https://sigrok.org/wiki/PulseView) or [GTKWave](https://gtkwave.sourceforge.net/), the free tools people use with logic analysers. You can then put the workbench's "should be" next to a real capture from your board and compare them edge by edge.

---

## On a real Pico

1 MHz is too fast to see or hear. Slow it down to make a sound: connect a passive piezo buzzer between GP15 and GND, and change the frequency:

```python
import rp2
from machine import Pin
from time import sleep


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def square():
    wrap_target()
    set(pins, 1)
    set(pins, 0)
    wrap()


sm = rp2.StateMachine(0, square, freq=2000, set_base=Pin(15))
sm.active(1)    # two cycles a wave at 2,000 Hz: a 1 kHz beep
sleep(1)
sm.active(0)
```

You'll hear a steady 1 kHz beep for a second. Change `freq` to 4000 and it goes up an octave. If you have a logic analyser, capture GP15 in PulseView at the full 2 MHz and compare it with the workbench's VCD.

---

## Try it Yourself

1. **Measure it:** in the workbench, drag across one full wave and check it reads 1 MHz.
2. **Uneven wave:** add `[1]` to `set(pins, 1)`. Predict the high time, low time and frequency, then measure them.
3. **Rewind:** run 40 cycles, then click back to cycle 9. Which instruction is highlighted?
4. **Challenge:** make a 25% duty cycle wave (high a quarter of the time) at exactly 250 kHz. What frequency and delays do you need?

---

## Common Issues

**Problem**: The drag box shows odd numbers like 24 cycles and 83.3 kHz.
**Solution**: Start and end your drag on two matching edges, such as two rising edges.
**Why**: The box measures whatever you drag across. 24 cycles is twelve waves, not one.

**Problem**: The diagram stops at a bright line and says *Step or Run to draw the rest*.
**Solution**: Step or Run further.
**Why**: The workbench only draws cycles that have run. It doesn't guess the future.

**Problem**: The buzzer makes no sound.
**Solution**: Use a *passive* buzzer, or a small speaker through a resistor.
**Why**: An active buzzer has its own oscillator and just wants a steady high, so a fast wave makes a buzz or nothing at all.

---

## Check your understanding

{% quiz %}
? The square wave program runs at 2 MHz. What frequency is the wave?
- [ ] 2 MHz
- [x] 1 MHz
- [ ] 500 kHz
> Each wave is two cycles: one high, one low.

? What happens when you click on the timing diagram?
- [x] The workbench goes back to that cycle, editor and registers included
- [ ] It deletes that cycle
- [ ] It sets a breakpoint
> Click to rewind, drag to measure.

? What is VCD for?
- [ ] Running the program on the board
- [x] Opening the timing diagram in tools like PulseView or GTKWave
- [ ] Saving the Python file
> It's the standard file format for logic analyser captures.
{% endquiz %}
