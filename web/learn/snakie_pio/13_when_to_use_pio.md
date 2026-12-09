---
layout: lesson
title: When to Use PIO
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/13_when_to_use_pio.jpg
date: 2026-12-09
previous: 12_debugging_pio.html
next: 14_project_pio_bumper.html
description: Choose between Python, the Pico's built-in peripherals and PIO for a
  timing job, and understand Snakie's PIO hints
percent: 84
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

By the end of this lesson you will be able to decide whether a timing job needs Python, one of the Pico's built-in peripherals, or PIO, and understand the PIO hints Snakie gives you.

---

## PIO is the third choice, not the first

Now that you can write PIO, it's tempting to use it for everything. Don't. The Pico has dedicated hardware for the common jobs, and it's easier to use:

- **`machine.PWM`** holds a steady pulse train, such as a servo's 50 Hz signal or an LED's brightness, with no code running
- **`machine.UART`**, **`machine.I2C`** and **`machine.SPI`** talk the standard buses, on particular pins
- **`machine.Timer`** runs a function at regular times, which is fine for anything slower than a few milliseconds

PIO is for the jobs in between: a protocol the chip has no hardware for, timing tighter than Python can manage, or something that must keep going whatever Python is doing.

```mermaid
flowchart TD
    A["A timing job"] --> B{"Is it a standard bus:<br/>UART, I2C or SPI?"}
    B -->|Yes| C["machine.UART / I2C / SPI<br/>(move to the right pins)"]
    B -->|No| D{"A steady wave or pulse,<br/>like a servo or LED dimming?"}
    D -->|Yes| E["machine.PWM"]
    D -->|No| F{"Slower than a few ms,<br/>and a little wobble is OK?"}
    F -->|Yes| G["Python, or machine.Timer"]
    F -->|No| H["PIO"]
```

---

## Sort these jobs

{% capture items %}
Talk to an I2C OLED display | left | The Pico has I2C hardware. Use machine.I2C on its I2C pins.
Read a wheel encoder at full motor speed | right | Every edge must be counted, even while Python is busy. PIO never misses one.
Hold a servo at 90 degrees | left | A servo wants a steady 50 Hz pulse. machine.PWM keeps it going for free.
Time an ultrasonic echo while the robot drives | right | The echo needs microsecond timing, and Python must not stop to wait for it.
Blink a status LED twice a second | left | Half a second is forever. Python or a Timer is fine.
Drive a NeoPixel strip with no pause in your program | right | The bits need sub-microsecond timing, and PIO sends them alongside Python.
Add a third serial port when both UARTs are in use | right | The Pico has two UARTs. PIO can be a third, on any pins.
Send serial on GP0 to a GPS module | left | GP0 is UART0's TX pin. Use machine.UART.
{% endcapture %}
{% include sorter.html title="Python or hardware, or PIO?" left="Python or a built-in peripheral" right="PIO" items=items %}

---

## Snakie's PIO hints

When you plug in a Pico, Snakie checks what its firmware supports, and if it has PIO, the **Problems** panel starts pointing out code that would be better as PIO, or better *not* as PIO. These hints only appear with a Pico connected, because they're about what *your* board can do. You'll recognise them by their titles:

| Hint | What it spots |
|---|---|
| *PIO measures the pulse without the jitter* | An echo timed with `ticks_us()` in a spin loop, or with `time_pulse_us()`, which is steadier but still stops the CPU |
| *A PIO state machine never misses a count* | A quadrature encoder decoded in Python, which drops counts at speed |
| *This is a job for PIO* | A loop bit-banging NeoPixel-style pulses |
| *Let PWM or PIO make this pulse train* | A loop toggling a pin with sleeps. A plain square wave should be PWM; anything fancier, PIO |
| *Check for a hardware SPI or I²C before bit-banging this* | Clock-and-data shifting done by hand. Try the hardware bus first, then PIO |
| *This PIO program will not fit* | A program over 32 instructions |
| *You are running out of state machines* | A file that builds most of the board's state machines |
{:class="table table-single"}

Each hint has a **Why?** link to a short article, and some have **Show me how** with a before and after. None of them rewrite your code for you. Moving to PIO or a hardware bus means rethinking the code, and sometimes moving wires, so Snakie points and explains, and you decide.

This is the kind of code that earns the first hint. It works, but it stops the CPU for the whole echo:

```python
from machine import Pin, time_pulse_us
from time import sleep_us, sleep

trig = Pin(3, Pin.OUT)
echo = Pin(2, Pin.IN)

while True:
    trig.value(1)
    sleep_us(10)
    trig.value(0)
    pulse = time_pulse_us(echo, 1, 30000)
    print("Distance:", pulse / 58, "cm")
    sleep(0.2)
```
{: .no-snakie }

You already know the PIO version: it's the echo timer from lesson 9.

---

## Budget your state machines

A Pico has 8 state machines and a Pico 2 has 12, and the four in each block share 32 instructions. A robot with NeoPixels, two wheel encoders, an echo timer and a few servos can run out. Tips:

- Use **PWM** for servos, not PIO
- Load the **same program** on several state machines: two encoders can share one copy of the encoder program, because the instructions are shared within a block
- Fold similar jobs into **one program** that handles several pins

{% include youtubeplayer.html id="qfT_Ndq-tJI" %}

In this video Kev shows the thinking behind Snakie: an editor that understands your code well enough to point out problems like these.

---

## Try it Yourself

1. **Plug in a Pico** and paste the `time_pulse_us` program into Snakie. Open the Problems panel and read the hint and its **Why?** article.
2. **Plan a robot:** list every timing job on a robot you'd like to build, and decide Python, peripheral or PIO for each one.
3. **Challenge:** count how many state machines and instructions your robot plan needs. Does it fit on a Pico? On a Pico 2?

---

## Common Issues

**Problem**: You don't see any PIO hints.
**Solution**: Connect a Pico, Pico W, Pico 2 or Pico 2 W running MicroPython.
**Why**: Snakie only gives board hints when it knows the board has PIO, and it finds that out from the connected board.

**Problem**: Your PIO program could have been one line of `machine.PWM`.
**Solution**: Use PWM, and keep the state machine for something only PIO can do.
**Why**: State machines and instruction space are scarce. PWM slices are plentiful.

**Problem**: A hardware bus is on the wrong pins for your wiring.
**Solution**: Move the wires to the bus's pins if you can. Only use PIO if you can't.
**Why**: Moving two wires is far simpler than writing and testing a protocol.

---

## Check your understanding

{% quiz %}
? Your robot needs to hold a servo still. What should you use?
- [ ] PIO
- [x] machine.PWM
- [ ] A Python loop with sleeps
> A steady 50 Hz pulse is exactly what PWM hardware does, for free.

? When do Snakie's PIO hints appear?
- [ ] Always
- [x] When a board with PIO, such as a Pico, is connected
- [ ] Only in the PIO workbench
> The hints are about what your board can do, so Snakie needs to know the board.

? Why is the instruction space a budget?
- [x] The four state machines in a block share 32 instructions
- [ ] Each instruction costs money
- [ ] Python can only load 32 lines
> Sharing one program between several state machines saves space.
{% endquiz %}
