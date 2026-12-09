---
title: Loops with X and Y
description: Use the X and Y scratch registers, labels and jmp to make counting loops, and stop at a breakpoint in the workbench
layout: lesson
type: page
cover: /learn/snakie_pio/assets/banners/04_loops_with_x_and_y.jpg
date_updated: 2026-12-09
---

![Course Cover Image]({{page.cover}}){:class="cover"}

---

By the end of this lesson you will be able to build a counting loop with `set()`, `label()` and `jmp()`, work out exactly how many cycles it takes, and stop it at a breakpoint in the workbench.

---

## Delays aren't enough

The longest delay is 31 cycles. At 2,000 Hz that's 16 ms, and the beacon from the last lesson needed seven instructions just to stay dark for 112 ms. A one-second blink would need far more than 32 instructions.

The answer is a **loop**: do the same short wait many times, and count with a register.

---

## A slow blink

```python
import rp2
from machine import Pin
from time import sleep


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def slow_blink():
    wrap_target()
    set(pins, 1)
    set(x, 31)                 # count 32 trips round the loop
    label("on")
    nop()          [31]        # 32 cycles a trip
    jmp(x_dec, "on")
    set(pins, 0)
    set(x, 31)
    label("off")
    nop()          [31]
    jmp(x_dec, "off")
    wrap()


sm = rp2.StateMachine(0, slow_blink, freq=2000, set_base=Pin(15))
sm.active(1)
sleep(5)
sm.active(0)
```

Three new things:

- **`set(x, 31)`** puts 31 into the X scratch register. X and Y are 32-bit registers, but `set()` can only load 0 to 31
- **`label("on")`** names a place in the program. A label isn't an instruction and takes no time
- **`jmp(x_dec, "on")`** means: *if X isn't zero, jump to "on"*. Either way, X goes down by one. So starting from 31, the loop runs 32 times: X = 31, 30, ... 1, 0, and the jump only falls through when X was already 0

---

## Counting the cycles

Each trip round the loop is `nop() [31]` (32 cycles) plus `jmp` (1 cycle) = 33 cycles. So:

- LED on: `set(pins, 1)` + `set(x, 31)` + 32 trips × 33 = 1 + 1 + 1,056 = **1,058 cycles**
- LED off: the same, 1,058 cycles
- One blink: 2,116 cycles, which at 2,000 Hz is **1.058 seconds**

Step through it and you'll see GP15 go high on cycle 1, low on cycle 1,059 and high again on cycle 2,117. That's the kind of exactness PIO gives you: you can predict every cycle on paper.

{% include pio_clock.html freq="2000" cycles="2116" %}

---

## Breakpoints

Stepping 2,000 cycles one at a time would take a while. Instead, set a **breakpoint**: click the line number beside `jmp(x_dec, "on")`. A red dot appears. Now press **Run**. The workbench runs until it's about to execute that line, then stops and says *Stopped at the breakpoint on line 13*.

![The workbench stopped at a breakpoint on the jmp line, with X = 31 shown at the end of the line and in the Scratch box](/learn/snakie_pio/assets/breakpoint.jpg){:class="img-fluid w-100"}

Look at the end of the highlighted line: `GP15 = 1 · X = 31`. Press **Run** again and it stops at the same line one trip later, with X = 30. Click the line number again to remove the breakpoint.

---

## The other jumps

`jmp()` can test other things too. You'll use several of them in this course:

| Condition | Jumps when |
|---|---|
| (none) | Always: `jmp("start")` |
| `not_x` / `not_y` | X (or Y) is zero |
| `x_dec` / `y_dec` | X (or Y) isn't zero, and takes one off either way |
| `x_not_y` | X and Y are different |
| `pin` | The jmp pin is high (lesson 9) |
| `not_osre` | The OSR still has bits left to send |
{:class="table table-single"}

There's no "add one" in PIO. Counting is always counting *down*.

---

## On a real Pico

Run it on your Pico with the LED on GP15. It blinks about once a second for five seconds.

---

## Try it Yourself

1. **Half speed:** change the program (not the frequency) so the LED stays on for about 1 second instead of half a second. Hint: a bigger delay is impossible, so add another `nop() [31]` inside the loop.
2. **Unequal blink:** on for 0.2 seconds, off for 1 second. Work out the X values first.
3. **Challenge:** use Y for an outer loop around the X loop so the LED stays on for about 10 seconds. How many cycles does your inner loop take, and how many times does Y go round?

---

## Common Issues

**Problem**: `set(x, 40)` makes the loop far too short.
**Solution**: Keep `set()` values between 0 and 31. For bigger numbers, use two nested loops, or send the number from Python (lesson 6).
**Why**: `set()` has only 5 bits for its number. A bigger value doesn't raise an error, it spills into the bits that say *where* to set, so `set(x, 40)` quietly runs as `set(x, 8)`. The workbench shows X = 8, which is how you'd spot it.

**Problem**: After the loop, X is 4294967295, not 0.
**Solution**: Nothing to fix. Set X again before you use it.
**Why**: `x_dec` takes one off even on the last trip, when X is 0, so X wraps round to the biggest 32-bit number.

**Problem**: Run stops too soon, or not at all.
**Solution**: Check for red dots in the gutter, and remove any you don't want.
**Why**: Run stops at every breakpoint, and when the machine has to wait for something.

---

## Check your understanding

{% quiz %}
? Starting with `set(x, 5)`, how many times does a `jmp(x_dec, "loop")` loop run?
- [ ] 5
- [x] 6
- [ ] 4
> It runs for X = 5, 4, 3, 2, 1 and 0. The jump only falls through when X was already 0.

? How many cycles does one trip of `nop() [31]` then `jmp(x_dec, "on")` take?
- [ ] 32
- [x] 33
- [ ] 31
> 32 for the nop and its delay, plus 1 for the jmp.

? What does `set(x, 40)` actually do?
- [ ] Raises an error
- [ ] Puts 40 in X
- [x] Quietly turns into a different instruction, here `set(x, 8)`
> `set()` only has room for 0 to 31. The workbench shows the real value of X.

? How do you set a breakpoint in the workbench?
- [x] Click the line number of an instruction
- [ ] Add `breakpoint()` to the program
- [ ] Press F8
> A red dot appears, and Run stops just before that instruction runs.
{% endquiz %}
