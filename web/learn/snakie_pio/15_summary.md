---
layout: lesson
title: Summary and What's Next
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/15_summary.jpg
date: 2026-12-09
previous: 14_project_pio_bumper.html
description: A recap of PIO and the Snakie workbench, a cheat sheet of every instruction,
  and where to go next
percent: 100
duration: 5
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

By the end of this lesson you will be able to recall every PIO instruction and workbench tool from this course, and choose a next project to try them on.

---

## What you've done

You started with a Python loop that couldn't keep time, and finished with a robot bumper running two state machines at once. Along the way you:

- Met the Pico's PIO blocks and state machines, and the TX FIFO, OSR, X, Y, ISR and RX FIFO inside each one
- Used all nine PIO instructions, plus delays, side-set, wrap, autopull and IRQ flags
- Worked out the timing of every program on paper, then checked it on the workbench's timing diagram
- Stepped, ran, rewound and measured programs in Snakie's PIO workbench, with no board
- Learned when PIO is the right tool, and when PWM, a hardware bus or plain Python is better

---

## Cheat sheet

| Instruction | Example | Does |
|---|---|---|
| `set()` | `set(pins, 1)`, `set(x, 31)` | Puts 0 to 31 on the set pins, X or Y |
| `jmp()` | `jmp(x_dec, "loop")` | Jumps, always or if a condition is true |
| `wait()` | `wait(1, pin, 0)` | Waits for a pin or an IRQ flag |
| `in_()` | `in_(pins, 2)` | Shifts bits into the ISR |
| `out()` | `out(pins, 1)`, `out(x, 1)` | Shifts bits out of the OSR |
| `push()` | `push()`, `push(noblock)` | Sends the ISR to the RX FIFO |
| `pull()` | `pull()` | Takes a word from the TX FIFO into the OSR |
| `mov()` | `mov(x, osr)`, `mov(isr, invert(x))` | Copies a register, optionally inverted or reversed |
| `irq()` | `irq(rel(0))` | Sets an IRQ flag |
| `nop()` | `nop() [31]` | Does nothing, for a cycle plus any delay |
{:class="table table-single"}

| Python | Does |
|---|---|
| `rp2.StateMachine(0, prog, freq=2000, set_base=Pin(15))` | Loads a program onto a state machine |
| `sm.active(1)` / `sm.active(0)` | Starts and stops it |
| `sm.put(value, shift)` / `sm.get()` | Writes to the TX FIFO / reads from the RX FIFO |
| `sm.tx_fifo()` / `sm.rx_fifo()` | How many words are waiting |
| `sm.irq(handler)` | Runs `handler(sm)` when the machine raises its IRQ flag |
| `sm.restart()` | Sends the program back to its start |
{:class="table table-single"}

**The workbench:** **Step through it** chip or the command palette to open it; <kbd>F10</kbd> step, <kbd>F8</kbd> run or pause, <kbd>Ctrl</kbd>+<kbd>F8</kbd> reset; click a line number for a breakpoint; click the timing diagram to rewind, drag to measure, **Copy as VCD** to export; the green button lets a waiting machine carry on.

**The timing rule:** every instruction takes one cycle plus its delay. Nothing else adds time.

---

## Ideas to try next

- **Wheel encoders:** count a quadrature encoder on two pins with PIO, so your robot knows exactly how far each wheel has turned
- **More serial:** write the receiver to go with lesson 7's transmitter
- **Sound:** turn the square wave into a tone player, with Python putting note lengths
- **Servos without PWM:** make one PIO program that drives four servo pulses from one FIFO

When you write them, step them in the workbench first. You'll find most bugs before a wire is connected.

---

## What's Next

- [Coding Faster in Snakie](/learn/snakie_code_tools/): Snakie's hints, refactors and Problems panel, including the PIO hints from lesson 13
- [Snakie Instruments - Oscilloscope, Multimeter and Plotter](/learn/snakie_instruments/): watch your robot's signals live
- [Raspberry Pi Pico with MicroPython - GPIO Mastery](/learn/micropython_gpio/): every way to use the Pico's pins

---

## Try it Yourself

1. **No notes:** close this page and write the slow blink from lesson 4 from memory. Step it to check.
2. **Explain it:** describe to a friend what the OSR and the TX FIFO are, using the pattern player as your example.
3. **Challenge:** pick one idea from the list above and build it.

---

## Check your understanding

{% quiz %}
? Which rule lets you work out a PIO program's timing on paper?
- [x] Every instruction takes one cycle plus its delay
- [ ] Every instruction takes 1 µs
- [ ] It depends on what Python is doing
> That's why PIO timing is exact.

? Which instruction sends a word back to Python?
- [ ] `pull()`
- [x] `push()`
- [ ] `out()`
> `push()` sends the ISR to the RX FIFO, and Python reads it with `sm.get()`.

? Which workbench tool would you use to check a pulse is exactly 10 µs?
- [ ] The Put box
- [x] Drag across the pulse on the timing diagram
- [ ] A breakpoint
> The drag box shows cycles, time and frequency.
{% endquiz %}
