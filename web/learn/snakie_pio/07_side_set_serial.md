---
layout: lesson
title: Side-set and a Serial Transmitter
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/07_side_set_serial.jpg
date: 2026-12-09
previous: 06_pull_and_out.html
next: 08_in_push_and_the_rx_fifo.html
description: Use side-set to change a pin in the same cycle as another instruction,
  and build a 115200 baud serial transmitter in five instructions
percent: 48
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

By the end of this lesson you will be able to use side-set to change a pin in the same cycle as another instruction, work out how side-set limits delays, and send serial data with a five-instruction PIO program.

---

## Two things at once

Every instruction we've written so far did one job. Often you want two in the same cycle: *load a counter **and** pull the pin low*, for example. Adding a `set(pins, 0)` costs an extra cycle, and in a tight protocol there's no cycle to spare.

**Side-set** solves this. Add `.side(value)` to any instruction and the side-set pins change to that value in the same cycle the instruction runs. It's free.

---

## A serial transmitter

Serial (UART) sends each byte as: a **start bit** (low), eight **data bits** with the lowest first, and a **stop bit** (high). The line rests high in between. At 115,200 baud every bit lasts 1/115,200 of a second, about 8.7 µs.

This is the transmitter from the MicroPython documentation, and it's also Snakie's **serial (UART) transmit** example:

```python
import rp2
from machine import Pin, UART
from time import sleep


@rp2.asm_pio(sideset_init=rp2.PIO.OUT_HIGH,
             out_init=rp2.PIO.OUT_HIGH,
             out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def uart_tx():
    pull()                      # wait for a byte
    set(x, 7)  .side(0)  [7]    # start bit: low for 8 cycles
    label("bitloop")
    out(pins, 1)         [6]    # one data bit, 8 cycles with the jmp
    jmp(x_dec, "bitloop")
    nop()      .side(1)  [6]    # stop bit: high


sm = rp2.StateMachine(0, uart_tx, freq=8 * 115200,
                      sideset_base=Pin(0), out_base=Pin(0))
sm.active(1)

# Loop back: a wire from GP0 to GP5, the Pico's own UART1 RX
uart = UART(1, baudrate=115200, tx=Pin(4), rx=Pin(5))

for c in "Hi robot\n":
    sm.put(ord(c))
sleep(0.1)
print("UART1 heard:", uart.read())
```

The state machine runs at 8 × 115,200 = 921.6 kHz, so **8 cycles is one bit**. Count them:

- Start bit: `set(x, 7) .side(0) [7]` loads the bit counter *and* pulls GP0 low, then holds for 7 more cycles: 8 cycles
- Each data bit: `out(pins, 1) [6]` (7 cycles) + `jmp` (1 cycle): 8 cycles, eight times
- Stop bit: `nop() .side(1) [6]` (7 cycles), then `pull()` for the next byte (1 cycle): 8 cycles

Notice GP0 is both the out pin *and* the side-set pin. `out()` drives the data bits; side-set drives the start and stop bits.

---

## Watch a letter go out

Step through it, put `"H"` in the **Put** box (with the quotes), then press **Step 8** about ten times.

![The serial transmitter after sending H: the timing diagram shows the start bit, the bits of 0x48 lowest first, and the stop bit](/learn/snakie_pio/assets/uart_h.jpg){:class="img-fluid w-100"}

"H" is 0x48, which is 01001000 in binary. Sent lowest bit first, that's 0, 0, 0, 1, 0, 0, 1, 0. On the timing diagram you can read the start bit (low), then three lows, a high, two lows, a high, a low, and the stop bit (high). The X band counts 7, 6, 5 ... 0 as the bits go. You've just decoded serial by eye.

The workbench's green button offers the characters your code puts, one at a time, from `"Hi robot\n"`.

---

## The price of side-set

An instruction has 5 bits for its delay. Side-set borrows some of them: one side-set pin takes one bit, leaving 4 bits, so **the delay can only go up to 15**. Two side-set pins leave 3 bits: up to 7. That's why this program uses `[7]` and `[6]` and never `[31]`.

There's one more catch. If *some* instructions use `.side()` and others don't, the side-set is **optional**, and MicroPython spends another bit marking which instructions have one. With one optional side-set pin, delays go up to 7. Our transmitter has `.side()` on only two instructions, so its side-set is optional, and its biggest delay is exactly 7. In the NeoPixel program in lesson 10, every instruction has `.side()`, so it isn't optional.

---

## On a real Pico

Put a jumper wire from **GP0 to GP5**. GP5 is the receive pin of the Pico's own hardware UART1, so the Pico listens to itself. Run the program and you'll see:

```text
UART1 heard: b'Hi robot\n'
```

You can also connect GP0 to the RX pin of a USB-serial adapter and read it in a terminal at 115200 baud. Remember to join the grounds.

---

## Try it Yourself

1. **Read another letter:** put `"K"` in the workbench and decode it from the timing diagram before you look up its code.
2. **Slower serial:** change the baud rate to 9600 in both places. Does it still loop back?
3. **Two stop bits:** change the stop bit so it lasts 16 cycles. Remember the delay limit.
4. **Challenge:** an inverted serial line rests low and has a high start bit. Change `OUT_HIGH`, the `.side()` values and Python so it works with an inverted receiver.

---

## Common Issues

**Problem**: `PIOASMError: delay too large`.
**Solution**: Lower the delay, or split the wait over two instructions.
**Why**: Side-set borrows delay bits. One side-set pin allows delays up to 15, or 7 if the side-set is optional. The workbench says this too: *Delay can be at most 15 here, because side-set uses 1 of the 5 bits.*

**Problem**: `UART1 heard: None`.
**Solution**: Check the wire really goes from GP0 to GP5, and that both baud rates match.
**Why**: `uart.read()` returns `None` when nothing arrived.

**Problem**: You get garbage characters.
**Solution**: Check `freq=8 * 115200` and the cycle counts: every bit must be exactly 8 cycles.
**Why**: If one bit is 7 or 9 cycles, the receiver samples the wrong bit.

---

## Check your understanding

{% quiz %}
? What does `.side(0)` on an instruction do?
- [x] Sets the side-set pin low in the same cycle as the instruction
- [ ] Adds a cycle that sets the pin low
- [ ] Runs the instruction on state machine 0
> Side-set is free: it happens alongside the instruction.

? With one side-set pin (not optional), what's the biggest delay?
- [ ] 31
- [x] 15
- [ ] 7
> Side-set takes one of the 5 delay bits, leaving 4: 0 to 15.

? In the transmitter, why is the clock 8 × 115,200 Hz?
- [ ] Because a byte has 8 bits
- [x] So that each serial bit lasts exactly 8 cycles
- [ ] It's the slowest the Pico can go
> The program spends 8 cycles on every bit, so the bit rate is the clock divided by 8.
{% endquiz %}
