---
layout: lesson
title: 'Project: A PIO Robot Bumper'
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/14_project_pio_bumper.jpg
date: 2026-12-09
previous: 13_when_to_use_pio.html
next: 15_summary.html
description: Build a robot bumper with two state machines, one timing an HC-SR04 echo
  and one driving a NeoPixel strip, while Python decides what to show
percent: 90
duration: 8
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

By the end of this lesson you will be able to run two PIO programs on two state machines at once, step each one in the workbench, and build a robot bumper that shows how close things are on a NeoPixel strip.

---

## The plan

A robot that can see what's in front of it, and shows you. An HC-SR04 on the front measures the distance, and a strip of 8 NeoPixels shows it: one calm green light when the way is clear, more lights as something gets closer, amber and then all red when it's very close.

Both timing jobs go to PIO:

- **State machine 0** runs the NeoPixel driver from lesson 10
- **State machine 1** runs the echo timer from lesson 9
- **Python** asks for a distance, decides on the lights, and puts the colours. It never has to time anything

```mermaid
flowchart LR
    PY["Python<br/>decides"] -->|"put(TIMEOUT)"| SM1["State machine 1<br/>echo_timer"]
    SM1 -->|"Trig GP3"| S["HC-SR04"]
    S -->|"Echo GP2<br/>(via divider)"| SM1
    SM1 -->|"get(): count"| PY
    PY -->|"put(colour, 8) x 8"| SM0["State machine 0<br/>ws2812"]
    SM0 -->|"DIN GP22"| NP["8 NeoPixels"]
```

Both programs fit in one PIO block: 4 + 10 = 14 of its 32 instructions.

---

## Wiring

| Part | Pin | Pico |
|---|---|---|
| HC-SR04 | VCC | VBUS (5 V) |
| HC-SR04 | Trig | GP3 |
| HC-SR04 | Echo | 1 kilohm to GP2, with 2 kilohm from GP2 to GND |
| HC-SR04 | GND | GND |
| NeoPixel strip | 5V | VBUS (5 V) |
| NeoPixel strip | DIN | GP22 |
| NeoPixel strip | GND | GND |
{:class="table table-single"}

With an HC-SR04P you can power the sensor from 3V3 and leave out the divider.

---

## The code

```python
# PIO bumper: an HC-SR04 timed by one state machine and a NeoPixel
# strip driven by another, while Python just does the thinking.
import rp2
from machine import Pin
from time import sleep, sleep_ms

NUM_LEDS = 8
TIMEOUT = 15000                # 30 ms of echo, about 5 m


@rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW,
             out_shiftdir=rp2.PIO.SHIFT_LEFT,
             autopull=True, pull_thresh=24)
def ws2812():
    T1 = 2
    T2 = 5
    T3 = 3
    wrap_target()
    label("bitloop")
    out(x, 1)               .side(0)    [T3 - 1]   # next bit, pin low
    jmp(not_x, "do_zero")   .side(1)    [T1 - 1]   # pin high
    jmp("bitloop")          .side(1)    [T2 - 1]   # a 1: stay high
    label("do_zero")
    nop()                   .side(0)    [T2 - 1]   # a 0: go low early
    wrap()


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def echo_timer():
    pull()                     # wait for Python to ask
    mov(x, osr)                # X = the timeout count
    set(pins, 1)       [9]     # 10 us trigger pulse
    set(pins, 0)
    wait(1, pin, 0)            # wait for the echo
    label("high")
    jmp(pin, "still_high")
    jmp("done")
    label("still_high")
    jmp(x_dec, "high")         # 2 us a trip while the echo is high
    label("done")
    mov(isr, x)
    push()


pixels = rp2.StateMachine(0, ws2812, freq=8_000_000, sideset_base=Pin(22))
sonar = rp2.StateMachine(1, echo_timer, freq=1_000_000,
                         set_base=Pin(3), in_base=Pin(2), jmp_pin=Pin(2))
pixels.active(1)
sonar.active(1)


def distance_cm():
    sonar.put(TIMEOUT)         # start a reading
    for ms in range(50):       # the answer comes within 50 ms
        if sonar.rx_fifo():
            left = sonar.get()
            return (TIMEOUT - left) * 2 / 58
        sleep_ms(1)
    sonar.restart()            # no echo at all: start again
    return None


def show(lit, colour):
    for i in range(NUM_LEDS):
        pixels.put(colour if i < lit else 0, 8)


GREEN = 0x200000               # colours are 0xGGRRBB
AMBER = 0x102000
RED = 0x002000

while True:
    d = distance_cm()
    if d is None or d > 60:
        show(1, GREEN)         # nothing close: one calm green light
    elif d > 30:
        show(3, GREEN)
    elif d > 15:
        show(5, AMBER)
    else:
        show(NUM_LEDS, RED)    # something is very close
    sleep(0.1)
```

The two PIO programs are exactly the ones you've already stepped through. What's new is all in Python:

- **Two `StateMachine` objects**, `pixels` on state machine 0 and `sonar` on 1. Each gets its own program, clock and pins. They run side by side, completely independently
- **`distance_cm()`** is the function from lesson 9, using `sonar`
- **`show(lit, colour)`** puts eight colours, one per pixel: `colour` for the first `lit` pixels and off for the rest. The state machine sends them while Python carries on
- **The main loop** is only decisions. Ten times a second it reads the distance and picks how many lights, and which colour

---

## Step both programs

Open the code in Snakie. Both `@rp2.asm_pio` functions get their own **Step through it** chip. Press the one beside `echo_timer`, or open the workbench and choose the program from the drop-down at the left of its bar:

![The workbench stepping echo_timer from the bumper project, chosen from the program drop-down, waiting for GP2 to go high](/learn/snakie_pio/assets/project_picker.jpg){:class="img-fluid w-100"}

The workbench reads each program's own `StateMachine(...)` line: `echo_timer` on state machine 1 at 1 MHz with GP2 and GP3, and `ws2812` on state machine 0 at 8 MHz with GP22. Step each one through a full job:

1. **echo_timer:** put 0x3A98, set GP2 high, step about 1,160 cycles (Step 8, or Run at Medium), set GP2 low, step on. It pushes about 14,420: (15,000 - 14,420) × 2 = 1,160 µs, which Python turns into 20 cm. That's the amber band
2. **ws2812:** put the first colour and check the first eight pulses are the green byte

The workbench steps one program at a time, so you've now checked each half on its own. The board tests them together.

---

## On a real Pico

Run it and wave your hand in front of the sensor:

| Distance | Lights |
|---|---|
| Nothing within 60 cm (or no echo) | 1 green |
| 30 to 60 cm | 3 green |
| 15 to 30 cm | 5 amber |
| Under 15 cm | All 8 red |
{:class="table table-single"}

Mount it on the front of a robot, and you've got a bumper that sees things before it hits them.

> **Teachers**: this project needs the parts from lessons 9 and 10 together, about 30 minutes to wire and test in pairs. Check every echo divider before power goes on. Groups without the parts can complete it in the workbench: step both programs through a 20 cm echo and the colours it should show.

---

## Try it Yourself

1. **Brighter when closer:** scale the brightness with distance as well as the number of lights.
2. **Distance bar:** light one pixel for every 10 cm, so the bar shrinks as things get closer.
3. **Stop the robot:** if you have a robot with motors, stop them when the distance is under 15 cm. Python still has nothing to time.
4. **Challenge:** add the press counter from lesson 8 on state machine 2, so a bump switch can reset a "near misses" count shown on the strip. That's three state machines and 20 instructions: does it still fit in one block?

---

## Common Issues

**Problem**: The lights work but the distance is always "no echo" (one green light).
**Solution**: Test the sensor on its own with the lesson 9 program, then check the divider and the Trig and Echo pins.
**Why**: `distance_cm()` returns `None` when nothing comes back, and the code shows one green light for that.

**Problem**: The strip shows the wrong colours or flickers when the sensor is near.
**Solution**: Join all the grounds, and keep the NeoPixel data wire short and away from the sensor wires.
**Why**: Both parts take bursts of current from VBUS. A shared, solid ground keeps the data signal clean.

**Problem**: `ValueError` or `OSError` when creating the second state machine.
**Solution**: Give each one a different number (0 and 1 here), and check both `freq` values.
**Why**: Each state machine can only run one program, and every clock must be one the divider can make.

---

## Check your understanding

{% quiz %}
? Why can both programs share one PIO block?
- [x] Together they're 14 instructions, under the block's 32
- [ ] Each block has its own copy of every program
- [ ] The NeoPixel program runs on the CPU
> The four state machines in a block share 32 instruction slots.

? What does Python do in this project?
- [ ] Times the echo
- [ ] Makes the NeoPixel pulses
- [x] Asks for distances, decides on the lights and puts the colours
> All the timing is in PIO. Python only makes decisions.

? The echo timer pushes 14,420 with `TIMEOUT = 15000`. How far away is the object?
- [ ] 5.8 cm
- [x] 20 cm
- [ ] 580 cm
> (15,000 - 14,420) × 2 = 1,160 µs. 1,160 ÷ 58 = 20 cm.
{% endquiz %}
