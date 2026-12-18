---
layout: lesson
title: Debugging PIO
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/12_debugging_pio.jpg
date: 2026-12-09
previous: 11_irq_talking_to_python.html
next: 13_when_to_use_pio.html
description: Read the workbench's error messages and assumptions, and find the common
  PIO bugs before they reach a board
percent: 78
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

By the end of this lesson you will be able to read the workbench's error messages and assumptions, and find the most common PIO bugs before you ever plug in a board.

---

## Why PIO bugs are hard on a board

On a real Pico, almost every PIO bug looks the same: the pin does nothing. A missing `set_init`, a wrong base pin, a state machine waiting for data, a delay that's off by one: all of them just look dead. You'd need an oscilloscope or logic analyser to tell them apart.

The workbench can tell them apart, because it shows you the inside of the machine. Here's how to use it as a debugger.

---

## Errors, with the line

Snakie reads your program the same way MicroPython's assembler does. When something can't be assembled, the chip in the editor says *has a problem to fix*, and the workbench shows the problem with its line number:

![The workbench showing "Line 6: Delay can be at most 15 here, because side-set uses 1 of the 5 bits", with a Show me line 6 button](/learn/snakie_pio/assets/error.jpg){:class="img-fluid w-100"}

Press **Show me line 6** and the editor jumps to it. This program caused it:

<!-- code-check: skip -->
```python
import rp2
from machine import Pin

@rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW, set_init=rp2.PIO.OUT_LOW)
def too_slow():
    set(pins, 1) .side(1) [31]
    set(pins, 0) .side(0) [31]

sm = rp2.StateMachine(0, too_slow, freq=2000, set_base=Pin(15), sideset_base=Pin(16))
```

On a board, MicroPython would stop with `PIOASMError: delay too large`, which is right but doesn't say which line. These are the errors you'll meet most:

| The workbench says | What's wrong |
|---|---|
| *Delay can be at most 15 here, because side-set uses 1 of the 5 bits* | A delay is too big for the side-set pins (lesson 7) |
| *There is no label("lop")* | A `jmp()` names a label that doesn't exist: usually a typo |
| *This program has 33 instructions; a PIO block holds 32* | Too long. The board only refuses it when it tries to load it |
{:class="table table-single"}

---

## Assumptions, with a way to fix them

The workbench also reads the `StateMachine(...)` line that uses your program, to find its clock and pins. If there isn't one, or it can't work something out, it says what it's assuming and lets you change it:

![The workbench assuming a 125 MHz clock and GP0 because no StateMachine uses the program, with Clock and First pin boxes](/learn/snakie_pio/assets/assumptions.jpg){:class="img-fluid w-100"}

*No StateMachine(...) uses square yet, so the workbench assumes set pins starts at GP0 and the clock is 125 MHz.* Type a clock and a first pin into the boxes to step it the way you mean to run it.

The same happens if you pass a pin in a variable, such as `in_base=button`. The workbench reads your code but doesn't run it, so it can't know what `button` is. Write the pin in the `StateMachine(...)` call, like `in_base=Pin(14, Pin.IN, Pin.PULL_UP)`, and it can.

---

## Bugs that assemble fine

The worst bugs aren't errors at all. The program assembles and runs, and does the wrong thing. Here's how each one shows up in the workbench:

| Bug | What the workbench shows |
|---|---|
| No `set_init` (or `out_init`, `sideset_init`) | The Pins section says *This program uses no pins* |
| `set(x, 40)` | X shows 8, not 40: `set()` only holds 0 to 31 |
| Wrong `set_base` or `out_base` | The Pins section shows a different GPIO from the one you wired |
| Python never puts anything | The sentence says it's *Waiting: the TX FIFO is empty* |
| A pin that never changes | The sentence says *Waiting for GP2 to go high* |
| Timing off by a cycle | Drag across the pulse on the timing diagram and count |
{:class="table table-single"}

---

## A debugging routine

1. **Read the chip.** *has a problem to fix* means it won't assemble. *10 of 32 instructions* means it will
2. **Check the Pins section** lists the GPIOs you wired, with the right roles (set, out, side-set, in, jmp pin)
3. **Step to the first wait.** Does it wait where you expect, for what you expect?
4. **Measure every pulse** on the timing diagram against your datasheet
5. **Then** run it on the board. If the board still disagrees, **Copy as VCD** and compare the workbench's diagram with a logic analyser capture

---

## What the workbench doesn't do (yet)

The workbench steps **one state machine at a time**. A file with two programs gets a drop-down to choose which one, but you can't watch two interact. It also doesn't know about the RP2350's extra PIO instructions, and Snakie's simulated board can't run `import rp2`. All of these are on Snakie's list. For anything that depends on two machines working together, step each one on its own, then test the pair on a board.

---

## Try it Yourself

1. **Find the bug:** paste the `too_slow` program into Snakie, fix it two different ways, and check the chip shows *2 of 32 instructions*.
2. **Typo hunt:** change a label in the beacon from lesson 3 to break it. What does the workbench say?
3. **Wrong pin:** run the slow blink with `set_base=Pin(16)` while your LED is on GP15. How would you spot it in the workbench?
4. **Challenge:** write a program with exactly 33 instructions, then fold it back under 32 with a loop.

---

## Common Issues

**Problem**: The workbench steps fine, but the board does nothing.
**Solution**: Check the wiring matches the Pins section, the board is a Pico (not another MicroPython board), and `sm.active(1)` is called.
**Why**: The workbench proves the program is right. It can't see your breadboard.

**Problem**: The workbench's clock isn't the one you meant.
**Solution**: Put `freq=` in the `StateMachine(...)` call as a number or a simple sum like `8 * 115200`.
**Why**: The workbench reads constant values, but not values your program calculates at run time.

**Problem**: The program assembles on the board but the workbench reports an error.
**Solution**: Look for a loop or a variable inside the PIO function that writes instructions.
**Why**: The workbench reads PIO bodies as a fixed list of instructions, and says so with the line rather than guessing.

---

## Check your understanding

{% quiz %}
? The editor chip says *has a problem to fix*. What does that mean?
- [ ] The board isn't connected
- [x] The program won't assemble, and the workbench shows why and on which line
- [ ] The program is too slow
> Press Show me line to jump to it.

? The Pins section says *This program uses no pins*, but your program has `set(pins, 1)`. What's missing?
- [x] `set_init` in the decorator
- [ ] `sm.active(1)`
- [ ] A delay
> Without `set_init`, the state machine has no set pins at all.

? The workbench says it assumes GP0 and 125 MHz. Why?
- [ ] Those are always the defaults on a real board
- [x] It couldn't find or read a `StateMachine(...)` call for this program
- [ ] The program has an error
> Add the StateMachine call, or type the clock and first pin into the boxes.

? Which of these can the workbench not show you?
- [ ] A delay that's too big
- [ ] A state machine waiting for data
- [x] Two state machines working together
> It steps one state machine at a time. Test pairs on a real board.
{% endquiz %}
