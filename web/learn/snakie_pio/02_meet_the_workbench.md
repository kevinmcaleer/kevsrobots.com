---
layout: lesson
title: Meet the PIO Workbench
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/02_meet_the_workbench.jpg
date: 2026-12-09
previous: 01_what_is_pio.html
next: 03_first_program_blink.html
description: Open Snakie's PIO workbench, step a program one clock cycle at a time,
  and learn every part of the screen
percent: 18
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

By the end of this lesson you will be able to open Snakie's PIO workbench on a program, step it one clock cycle at a time, and find each part of the state machine on screen.

---

## Three ways in

The workbench is a tab in Snakie's bottom sheet, beside Console, Problems, Board and Ask AI. It isn't there until you ask for it. There are three ways to ask:

1. **The chip in the editor.** Any function marked `@rp2.asm_pio` gets a green **Step through it** chip at the end of its `def` line, with how much of the 32-instruction memory it uses, such as *10 of 32 instructions*
2. **The command palette.** Press <kbd>Ctrl</kbd>+<kbd>Shift</kbd>+<kbd>P</kbd> and type `PIO`. **PIO workbench: step through a PIO program** opens it on the file you have open, and four **PIO example** entries (blink, square wave, NeoPixels and serial transmit) open an example and step through it
3. **The empty workbench.** Opened on a file with no PIO program, it offers the same four examples as buttons

Let's use the blink example. Here it is, so you can also open it from this page:

```python
# Blink an LED with PIO: a tiny program that
# runs on its own state machine, not the CPU.

import rp2
from machine import Pin
from time import sleep


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def blink():
    wrap_target()
    set(pins, 1)   [31]   # LED on, then wait 31 more cycles
    nop()          [31]
    nop()          [31]
    nop()          [31]
    nop()          [31]
    set(pins, 0)   [31]   # LED off
    nop()          [31]
    nop()          [31]
    nop()          [31]
    nop()          [31]
    wrap()


# 2000 cycles a second: 160 on, 160 off, about 6 blinks a second.
sm = rp2.StateMachine(0, blink, freq=2000, set_base=Pin(25))
sm.active(1)
sleep(3)
sm.active(0)
```

Press **Open in Snakie** on the code block, then press **Step through it** beside `def blink():`. Don't worry about what the instructions mean yet. That's the next lesson.

---

## A tour of the screen

![The PIO workbench stepping the blink example: the editor highlights the line about to run, and the PIO tab shows the state machine and a timing diagram](/learn/snakie_pio/assets/workbench.jpg){:class="img-fluid w-100"}

**The editor is the listing.** While the workbench is open, the line about to run is highlighted and its line number turns into a green chip. At the end of that line, in faint text, are the machine's values right now, such as `GP25 = 1 · X = 0 · 29 delay cycles left`. You never have to look away from your code to know what's going on.

**The bar along the top of the tab:**

| Control | What it does |
|---|---|
| Program name | Which `@rp2.asm_pio` program you're stepping, its state machine number and its clock. A file with several programs gets a drop-down here |
| **Step** (<kbd>F10</kbd>) | Runs exactly one clock cycle |
| **Step 8** | Runs eight cycles |
| **Run** / **Pause** (<kbd>F8</kbd>) | Keeps stepping until you pause, a breakpoint, or the machine has to wait |
| Speed | Slow, Medium or Fast: 4, 40 or 2,000 cycles a second |
| **Reset** (<kbd>Ctrl</kbd>+<kbd>F8</kbd>) | Starts the state machine again from the first instruction |
| cycle and time | How many cycles have run, and how long that is at this clock |
| **✕** | Puts the workbench away until you ask for it again |
{:class="table table-single"}

**The sentence** under the bar says what the last cycle did, in plain words: *Set GP25 high*, or *Holding still: delay cycle 2 of 31, 29 to go*. Tap the code at its start to jump to that line.

**The machine**, on the left, follows the picture from the last lesson: **Data in** (the TX FIFO and a **Put** box), the **OSR**, **Scratch** (X and Y, as bits and as a number), **Pins**, and **Data out** (the ISR and RX FIFO, with a **Take** button). Parts a program doesn't use say so.

**The timing diagram**, on the right, draws every pin, X and the program counter over time. Click it to go back to any earlier cycle, and drag across it to measure. We'll use it properly in lesson 5.

---

## Nothing is ever greyed out

Sometimes a state machine has to wait: for Python to put a value, for a pin to change, for an IRQ flag. On a real board you'd just see nothing happening. In the workbench, **Step** still works and says *why* it's waiting, and a green button appears that does whatever lets it carry on: put the next value your own code puts, take a value, change the pin. You'll meet these from lesson 6.

---

## On a real Pico

The workbench needs no board, but the program is real MicroPython. To run it on a Pico, connect your board in Snakie and press **Run**. The onboard LED flashes about six times a second for three seconds.

On a **Pico W or Pico 2 W**, the onboard LED is wired to the radio chip, not a GPIO pin, so PIO can't reach it. Wire an LED and a 220 ohm resistor from GP15 to GND and change `Pin(25)` to `Pin(15)`.

If you press **Run** on Snakie's simulated board instead, you'll get `ImportError: no module named 'rp2'`:

![Running a PIO program on Snakie's virtual board: ImportError, no module named rp2](/learn/snakie_pio/assets/no_rp2.jpg){:class="img-fluid w-100"}

The simulated board doesn't have PIO. Snakie offers to search for an `rp2` library, but there's nothing to install: `rp2` is built into the MicroPython firmware on every real Pico. Stepping is the workbench's job, and running is the real board's.

---

## Try it Yourself

1. **Step ten times** with <kbd>F10</kbd> and read each sentence. How many cycles does the LED stay on?
2. **Try all three speeds.** Press Run at Slow, then Medium, then Fast, and watch the cycle counter.
3. **Open the other examples** from the command palette and find the TX FIFO, OSR and pins in each one.
4. **Challenge:** Close the workbench with ✕, then get it back without using the chip.

---

## Common Issues

**Problem**: There's no **Step through it** chip.
**Solution**: Check the function has `@rp2.asm_pio(...)` directly above its `def`, and that the file starts with `import rp2`.
**Why**: The chip only appears beside functions Snakie can read as PIO programs.

**Problem**: <kbd>F8</kbd> or <kbd>F10</kbd> does something else.
**Solution**: Click inside the PIO tab first, or use the buttons.
**Why**: The keys only belong to the workbench while its tab is showing. Some laptops also need <kbd>Fn</kbd> for function keys.

**Problem**: Run on the simulated board says `no module named 'rp2'`.
**Solution**: Use the workbench to step it, or run it on a real Pico. Don't search for or install an `rp2` library.
**Why**: Snakie's simulated board has no PIO hardware to run it on, and real Picos already have `rp2` built in.

---

## Check your understanding

{% quiz %}
? What does one press of Step do?
- [ ] Runs one line of Python
- [x] Runs one clock cycle of the state machine
- [ ] Runs the whole program once
> One cycle: an instruction, or one cycle of an instruction's delay.

? Where can you see the machine's values without leaving your code?
- [x] In faint text at the end of the highlighted line in the editor
- [ ] Only in the Console
- [ ] In the Problems panel
> The editor is the listing: the line about to run is highlighted and its values sit at the end.

? Why does Run on Snakie's simulated board fail with this program?
- [ ] The program has a bug
- [x] The simulated board has no `rp2` module, so no PIO
- [ ] PIO only works on the Pico 2
> The workbench steps the program for you instead, and a real Pico runs it.
{% endquiz %}
