---
layout: course_overview
title: PIO on the Pico - Step Through It in Snakie
author: Kevin McAleer
cover: /learn/snakie_pio/assets/cover.jpg
date: 2026-12-09
description: The Raspberry Pi Pico has tiny co-processors called PIO state machines
  that switch pins with perfect timing while Python gets on with something else. Learn
  to write PIO programs in MicroPython and watch them run one clock cycle at a time
  in Snakie's PIO workbench, no board needed, then build a robot bumper that times
  an ultrasonic echo and lights a NeoPixel strip, both in PIO.
level: intermediate
course_duration: 1h 39m
lesson_count: 16
first_lesson: 00_intro.html
quiz_total: 52
video: QVe9meIHZtk
outcomes:
- Explain what a PIO state machine is, and when to use one instead of Python, PWM
  or a hardware bus
- Write a PIO program with set, nop, jmp, wait, in, out, push, pull, mov and irq,
  plus delays and side-set
- Step a program one clock cycle at a time in Snakie's PIO workbench, with breakpoints,
  rewind and a timing diagram
- Work out a state machine's frequency and the timing of every pulse, and measure
  it on the timing diagram
- Pass data between Python and PIO through the FIFOs, and signal Python with an IRQ
- Build a PIO bumper that times an HC-SR04 echo and drives a NeoPixel strip on two
  state machines
prerequisites:
- Learn MicroPython - The basics (variables, loops, functions)
- Getting Started with Snakie
- Helpful, Raspberry Pi Pico with MicroPython - GPIO Mastery
you_need:
- Snakie in a web browser (app.snakie.org) or the Snakie desktop app, version 0.94.15
  or later
- Nothing else for the workbench lessons, which need no board
- For the real runs, a Raspberry Pi Pico, Pico W, Pico 2 or Pico 2 W with MicroPython,
  a breadboard and jumper wires
- An LED and a 220 ohm resistor, a push button, an HC-SR04 ultrasonic sensor (or the
  3.3 V HC-SR04P), a 1 kilohm and a 2 kilohm resistor, and a strip of 8 WS2812 NeoPixels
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
