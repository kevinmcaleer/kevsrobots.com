---
layout: lesson
title: IRQ Flags - Telling Python Something Happened
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/11_irq_talking_to_python.jpg
date: 2026-12-09
previous: 10_autopull_and_neopixels.html
next: 12_debugging_pio.html
description: Raise an IRQ flag from PIO, run a Python handler when it fires, and see
  and clear flags in the workbench
percent: 72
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

By the end of this lesson you will be able to raise an IRQ flag from a PIO program, run a Python function the moment it fires, and watch and clear flags in the workbench.

---

## Don't keep asking, get told

In lesson 6, Python put four patterns and then slept for a guessed eight seconds. Guessing is fragile. It's much neater if the state machine **tells** Python "I've finished that pattern", and Python sends the next one at exactly the right moment. That's what IRQ flags are for.

Each PIO block has eight **IRQ flags**, numbered 0 to 7. A program sets one with `irq()`. Flags 0 to 3 can interrupt the CPU, which runs a Python function you choose. Flags 4 to 7 are for state machines to signal each other.

---

## The pattern player, with a signal

Here's the pattern program from lesson 6 with one new instruction at the end, and a Python handler that queues the next pattern:

```python
import rp2
from machine import Pin
from time import sleep

HEARTBEAT = 0b101
SOS = 0b00000101010001110111011100010101
patterns = [HEARTBEAT, HEARTBEAT, SOS]
shown = 0


@rp2.asm_pio(out_init=rp2.PIO.OUT_LOW, out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def pattern():
    pull()                     # wait for a pattern
    set(x, 31)
    label("bit")
    out(pins, 1)   [31]
    nop()          [31]
    nop()          [31]
    jmp(x_dec, "bit")
    irq(rel(0))                # tell Python: that pattern is finished


def finished(machine):
    global shown
    shown += 1
    machine.put(patterns[shown % len(patterns)])


sm = rp2.StateMachine(0, pattern, freq=2000, out_base=Pin(15))
sm.irq(finished)
sm.active(1)
sm.put(patterns[0])

for i in range(10):
    print("Patterns shown:", shown)
    sleep(2)
sm.active(0)
```

**`irq(rel(0))`** sets IRQ flag 0, *relative to this state machine*. `rel()` adds the state machine's number within its block, so the same program on state machine 1 would set flag 1. That way several copies of a program don't trip over each other's flags.

**`sm.irq(finished)`** tells MicroPython to call `finished()` whenever this state machine raises its flag. MicroPython passes the state machine in, so the handler can `put()` the next pattern straight away, and it clears the flag for you.

The program never waits for Python here. It raises the flag and wraps round to `pull()`, where it waits for the next pattern, which the handler has usually put already. The LED goes from one pattern to the next with no gap and no guessing, playing heartbeat, heartbeat, SOS on repeat.

---

## Flags in the workbench

The workbench shows an **IRQ flags** section as soon as a flag is set. Step through the program, put a pattern (type `5` in the Put box), step once more, then set the speed to **Fast** and press **Run**. After 32 bits the program reaches `irq(rel(0))` and **IRQ 0** lights up:

![The workbench after a full pattern: the IRQ flags section shows IRQ 0 set, and the machine waits at pull for the next pattern](/learn/snakie_pio/assets/irq_flag.jpg){:class="img-fluid w-100"}

There's no Python handler in the workbench, so the flag stays set. Tap **IRQ 0** to clear it, as MicroPython would.

Two more forms of `irq()` make a state machine *wait*:

- **`irq(block, rel(0))`** sets the flag and waits until something clears it: a Python handler, or another state machine
- **`wait(1, irq, 4)`** waits until flag 4 is set (and clears it), so one state machine can wait for a signal from another

When a program waits on a flag, the workbench's green button sets or clears it for you.

---

## On a real Pico

Run it with the LED on GP15. The console counts patterns every two seconds, and the LED plays them back to back.

---

## Try it Yourself

1. **Count bits:** move `irq(rel(0))` inside the loop, after `out()`. What does `shown` count now, and how fast does it climb?
2. **Wait for Python:** change it to `irq(block, rel(0))` and step through it in the workbench. What does the machine wait for, and what does the green button do?
3. **Challenge:** run the same program on state machines 0 and 1, with two LEDs, and one handler that tells them apart with `machine is sm0`.

---

## Common Issues

**Problem**: The handler never runs.
**Solution**: Call `sm.irq(handler)` before `sm.active(1)`, and use a flag from 0 to 3 (`rel(0)` is fine on any state machine).
**Why**: Only flags 0 to 3 can interrupt the CPU.

**Problem**: Python crashes with a `MemoryError` or odd errors in the handler.
**Solution**: Keep handlers short: set a variable or put a value, and do the real work in your main loop.
**Why**: Handlers interrupt your program at any moment. Long or memory-hungry handlers cause trouble.

**Problem**: The program freezes at `irq(block, ...)`.
**Solution**: Make sure something clears the flag, such as a Python handler.
**Why**: `block` means "wait until the flag is cleared".

---

## Check your understanding

{% quiz %}
? What does `rel(0)` do in `irq(rel(0))`?
- [ ] Clears flag 0
- [x] Uses flag 0 plus the state machine's number, so each machine has its own flag
- [ ] Repeats the IRQ 0 times
> On state machine 2, `irq(rel(0))` sets flag 2.

? Which IRQ flags can run a Python handler?
- [x] 0 to 3
- [ ] 4 to 7
- [ ] All eight
> Flags 4 to 7 are for state machines to signal each other.

? What does `irq(block, rel(0))` do that `irq(rel(0))` doesn't?
- [ ] Sets two flags
- [x] Waits until the flag is cleared
- [ ] Stops the state machine
> Without `block`, the program sets the flag and carries straight on.
{% endquiz %}
