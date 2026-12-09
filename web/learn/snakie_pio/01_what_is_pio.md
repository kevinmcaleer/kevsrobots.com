---
layout: lesson
title: What is PIO?
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/01_what_is_pio.jpg
date: 2026-12-09
previous: 00_intro.html
next: 02_meet_the_workbench.html
description: Why Python can't promise exact timing, what a PIO state machine is, and
  the parts inside one
percent: 12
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

By the end of this lesson you will be able to explain why Python can't promise exact timing, say what a PIO state machine is, and name the parts inside one.

---

## Python is quick to write, not quick to run

Let's start with a test. This program flips a pin as fast as Python can and times each flip:

```python
from machine import Pin
from time import ticks_us, ticks_diff

led = Pin(15, Pin.OUT)
times = []

for i in range(20):
    start = ticks_us()
    led.toggle()
    times.append(ticks_diff(ticks_us(), start))

print("Each toggle took (microseconds):", times)
print("Fastest:", min(times), "Slowest:", max(times))
```

On a real Pico, most toggles take a few microseconds, but not all of them take the same time. Now and then one is much slower, because the interpreter stopped to do something else, such as collecting garbage. Run it a few times on a board and watch the slowest number jump about.

For an LED that doesn't matter. For these jobs it does:

- **NeoPixels** read each bit from the *length* of a pulse: about 0.4 µs high means 0, about 0.8 µs means 1. Python can't make pulses that short, let alone reliably
- **An ultrasonic sensor** reports distance as the length of an echo pulse. Every 58 µs is a centimetre, so a 300 µs pause in your timing loop is 5 cm of error
- **Serial protocols** that the Pico has no hardware for need every bit on time, at the same speed, every time

---

## Meet the state machines

The Pico's chip has extra processors built in just for pins. They're called **PIO blocks** (programmable input/output), and each block has four **state machines**.

| Chip | Boards | PIO blocks | State machines |
|---|---|---|---|
| RP2040 | Pico, Pico W | 2 | 8 |
| RP2350 | Pico 2, Pico 2 W | 3 | 12 |
{:class="table table-single"}

A state machine is a very small, very simple processor. It runs one instruction every clock cycle, with no interruptions and no garbage collection, so if your program says "high for 3 cycles, low for 7", that's exactly what the pin does. Forever, until you stop it.

Each PIO block has room for **32 instructions** in total, shared by its four state machines. That sounds tiny, and it is. PIO programs are short loops that do one pin job well, and Python does the thinking.

---

## What's inside a state machine

Here's the picture you'll see again and again in the PIO workbench. Data comes in from Python on the left, goes through the machine, and can come back out on the right.

```mermaid
flowchart LR
    PY1["Python: sm.put()"] --> TX["TX FIFO<br/>4 words"]
    TX -->|"pull()"| OSR["OSR<br/>output shift register"]
    OSR -->|"out()"| PINS["Pins"]
    OSR -->|"mov() / out()"| XY["X and Y<br/>scratch registers"]
    PINS -->|"in_()"| ISR["ISR<br/>input shift register"]
    XY -->|"mov()"| ISR
    ISR -->|"push()"| RX["RX FIFO<br/>4 words"]
    RX --> PY2["Python: sm.get()"]
```

- **TX FIFO and RX FIFO**: two queues of four 32-bit words. Python puts values into the TX FIFO and takes them out of the RX FIFO. FIFO means *first in, first out*
- **OSR** (output shift register): holds the word the machine is sending, and shifts bits out of it a few at a time
- **ISR** (input shift register): collects bits the machine reads, until they're pushed back to Python
- **X and Y**: two 32-bit scratch registers, used as counters and for decisions
- **The pins**: a state machine can set them, read them, and wait for them to change

---

## Nine instructions

PIO has just nine instructions. You'll meet every one of them in this course:

| Instruction | What it does | First lesson |
|---|---|---|
| `set()` | Puts a small number (0 to 31) on pins or into X or Y | 3 |
| `jmp()` | Jumps to a label, always or only if something is true | 4 |
| `pull()` | Takes a word from the TX FIFO into the OSR | 6 |
| `out()` | Shifts bits out of the OSR to pins or a register | 6 |
| `in_()` | Shifts bits from pins or a register into the ISR | 8 |
| `push()` | Sends the ISR to the RX FIFO | 8 |
| `mov()` | Copies one register to another, optionally inverted | 8 |
| `wait()` | Waits for a pin (or an IRQ flag) to be high or low | 8 |
| `irq()` | Sets or clears an IRQ flag, so Python or another state machine can react | 11 |
{:class="table table-single"}

Plus `nop()`, which does nothing for a cycle. In MicroPython it's really `mov(y, y)`.

---

## A real example: giving a robot a voice

In this video Kev ports SAM, a speech synthesiser from 1982, to the Pico. The sound comes from a tiny PIO program that turns 8-bit audio samples into a pulse stream on a single pin, with DMA feeding it samples so the CPU is free the whole time. That's PIO's job in a nutshell: the timing-critical bit in hardware, everything else in Python.

{% include youtubeplayer.html id="S0djkk-CtBY" %}

---

## Try it Yourself

1. **Run the toggle test** on a real Pico three times and write down the fastest and slowest toggle each time.
2. **Make Python busy.** Add `junk = [i for i in range(100)]` inside the loop and run it again. What happens to the slowest time?
3. **Challenge:** At the speed of sound, 58 µs of echo is 1 cm of distance. Using your slowest time, how many centimetres of error could one slow loop add to a distance reading?

---

## Common Issues

**Problem**: Every toggle takes the same time in the browser.
**Solution**: Run the test on a real Pico.
**Why**: The simulated board in your browser runs on your computer's clock, so its timing tells you nothing about the Pico's.

**Problem**: You think PIO makes Python faster.
**Solution**: Think of PIO as a helper that runs beside Python.
**Why**: Your Python runs at the same speed as before. PIO takes the timing-critical pin work off its hands.

---

## Check your understanding

{% quiz %}
? Why can't Python on the Pico promise exact timing?
- [ ] The Pico's clock is not accurate
- [x] The interpreter sometimes pauses to do other work, such as garbage collection
- [ ] Python can only toggle a pin once a second
> The clock is fine. The interpreter just can't promise that nothing else happens between two lines of your code.

? How many PIO state machines does a Pico (RP2040) have?
- [ ] 2
- [ ] 4
- [x] 8
> Two PIO blocks with four state machines each. The Pico 2 (RP2350) has three blocks, so 12.

? Which part of a state machine does Python put values into?
- [x] The TX FIFO
- [ ] The ISR
- [ ] The X register
> `sm.put()` adds a word to the TX FIFO. The program takes it with `pull()`.

? How many instructions can one PIO block hold?
- [ ] 8
- [x] 32, shared by its four state machines
- [ ] As many as you like
> Programs have to be short. Python does the thinking; PIO does the timing.
{% endquiz %}
