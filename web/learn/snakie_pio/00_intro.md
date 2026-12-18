---
layout: lesson
title: PIO on the Pico - Step Through It in Snakie
author: Kevin McAleer
type: page
cover: /learn/snakie_pio/assets/banners/00_intro.jpg
date: 2026-12-09
next: 01_what_is_pio.html
description: Meet the Pico's PIO state machines and Snakie's PIO workbench, and see
  what you'll build in this course
percent: 6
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

{% include youtubeplayer.html id="QVe9meIHZtk" %}

---

## Overview

Python on a Raspberry Pi Pico is quick to write, but it can't promise *when* things happen. A garbage collection, a `print()` or an interrupt can pause your program for hundreds of microseconds. That's fine for blinking an LED. It's not fine for a NeoPixel strip that needs pulses accurate to a few hundred nanoseconds, or a distance sensor whose echo you're trying to time.

The Pico's answer is **PIO** (programmable input/output): small extra processors called **state machines** that sit beside the pins and run tiny programs with exact timing, one instruction every clock cycle, while Python does something else.

PIO has a reputation for being hard. Mostly that's because you can't see it working: a program runs on a separate processor at millions of steps a second, and if it's wrong, the pin just does nothing. **Snakie's PIO workbench** fixes that. It runs a PIO program one clock cycle at a time, in your browser, with no board. You see every register, every pin and every value moving through the machine, with a sentence explaining each step and a timing diagram you can measure.

So in this course you'll write real MicroPython PIO programs, step through them in the workbench until you understand every cycle, and then run them on a Pico.

---

## Course Content

- What PIO is, and the parts of a state machine
- The PIO workbench: stepping, running, breakpoints, rewinding and the timing diagram
- Setting pins with exact timing, using delays and loops
- Sending data from Python with `put()`, `pull()` and `out()`
- Side-set, to change a pin in the same cycle as another instruction (a serial transmitter)
- Reading pins with `wait()`, `in_()` and `push()`, and getting the result with `get()`
- Autopull, shift direction and a NeoPixel driver
- IRQ flags, so PIO can tell Python something has happened
- Debugging PIO, and deciding when PIO is the right tool at all
- A final project: a robot bumper that times an ultrasonic echo and lights a NeoPixel strip, both in PIO

---

## Key Results

By the end of the course you will be able to:

- Read a PIO program and say what every instruction does and how long it takes
- Write your own PIO programs and load them onto a state machine from MicroPython
- Use the workbench to find a bug in a PIO program without a board or an oscilloscope
- Pick the right tool for a timing job: Python, PWM, a hardware bus, or PIO
- Build a robot bumper that runs two state machines at once

---

## What you'll need

- **Snakie**, in a web browser at [app.snakie.org](https://app.snakie.org) or as the desktop app. The PIO workbench arrived in Snakie 0.94.15
- **Nothing else for the workbench lessons.** The workbench needs no board
- **For the real runs**, a Raspberry Pi Pico, Pico W, Pico 2 or Pico 2 W running MicroPython, a breadboard and jumper wires
- **Parts:** an LED and a 220 ohm resistor, a push button, an HC-SR04 ultrasonic sensor (or the 3.3 V HC-SR04P), a 1 kilohm and a 2 kilohm resistor, and a strip of 8 WS2812 NeoPixels

---

## Before you start

This course assumes you can write a little MicroPython: variables, loops, functions and `machine.Pin`. If not, take these first:

- [Learn MicroPython - The basics](/learn/micropython/)
- [Getting Started with Snakie](/learn/snakie_getting_started/)
- Helpful: [Raspberry Pi Pico with MicroPython - GPIO Mastery](/learn/micropython_gpio/)

You don't need to know any assembly language. PIO has only nine instructions, and we'll meet them one or two at a time.

---

## How the course works

Every lesson opens with what you'll be able to do by the end of it. Most lessons have a PIO program for you to open in Snakie and step through. On this site, press **Open in Snakie** on a code block, then press **Step through it** beside the PIO function in the editor.

The play button on a code block can't run PIO programs here, because the simulated board in the page has no `rp2` module. That's why the workbench exists: it does the stepping instead, and the last part of each lesson runs the same program on a real Pico.

Each lesson ends with **Try it Yourself** exercises, **Common Issues** and a short quiz.

> **Teachers**: this course suits older secondary students, college students and keen makers who already know some MicroPython. Allow 30 to 45 minutes a lesson. Every workbench lesson works with no hardware at all, on any computer with a modern browser, so a whole class can take part with no kit. For the real runs, one Pico, breadboard and parts kit per pair is plenty. The HC-SR04 runs on 5 V and needs a two-resistor divider on its echo pin (lesson 9 shows how), so check that wiring before anyone plugs in.
