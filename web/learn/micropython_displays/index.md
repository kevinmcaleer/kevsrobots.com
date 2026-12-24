---
layout: course_overview
title: MicroPython Displays - OLEDs, SPI Screens and PicoGraphics
author: Kevin McAleer
cover: /learn/micropython_displays/assets/cover.jpg
date: 2026-12-09
description: 'Put a screen on your Raspberry Pi Pico. Learn how small displays work,
  drive SSD1306 and SH1106 OLEDs over I2C and SPI with framebuf, then move up to colour
  with Pimoroni''s PicoGraphics library, while you build Robot Dash: a status screen
  for a robot with a face, a distance gauge and an uptime line.'
level: intermediate
course_duration: 1h 56m
lesson_count: 15
first_lesson: 00_intro.html
quiz_total: 48
video: K0X4W09tiEA
outcomes:
- Explain how a framebuffer, a bus and a driver chip turn your code into pixels, and
  work out how much RAM a screen needs
- Choose between I2C and SPI for a screen, and wire and drive SSD1306 and SH1106 OLEDs
  from MicroPython
- Draw text, shapes, bitmaps and smooth animation with framebuf, and look after an
  OLED so it doesn't burn in
- Spot and fix the SH1106 "SSD1306 compatible" trap
- Use Pimoroni's PicoGraphics for colour screens, pens, fonts and buttons, and pick
  a pen type that fits in RAM
- Write drawing code that works on any screen by passing the display in as an argument
prerequisites:
- Learn MicroPython - The basics (variables, loops, functions)
- MicroPython GPIO, for buttons and pins
- Helpful, Talking to the World - Working with I2C and SPI
you_need:
- A Raspberry Pi Pico, Pico W, Pico 2 or Pico 2 W with a USB cable, and Thonny or
  Snakie
- A 0.96 inch 128x64 SSD1306 I2C OLED (four pins)
- Optional, a 7-pin SPI SSD1306 OLED and a 1.3 inch SH1106 OLED
- A 10k potentiometer, a breadboard and jumper wires
- For the colour lessons, a Pimoroni Pico Display Pack (1.14 inch, 240x135) and Pimoroni's
  MicroPython firmware
navigation:
- name: MicroPython Displays - OLEDs, SPI Screens and PicoGraphics
- content:
  - section: Introduction
    content:
    - name: MicroPython Displays - OLEDs, SPI Screens and PicoGraphics
      link: 00_intro.html
  - section: How screens work
    content:
    - name: How Small Displays Work
      link: 01_how_small_displays_work.html
    - name: I2C or SPI for a Screen?
      link: 02_i2c_or_spi_for_a_screen.html
  - section: Mono OLEDs with framebuf
    content:
    - name: Wiring an SSD1306
      link: 03_wiring_an_ssd1306.html
    - name: Drawing with framebuf
      link: 04_drawing_with_framebuf.html
    - name: Icons and Bitmaps
      link: 05_icons_and_bitmaps.html
    - name: Animation and Speed
      link: 06_animation_and_speed.html
    - name: The SH1106 Trap
      link: 07_the_sh1106_trap.html
  - section: SPI and the mono Robot Dash
    content:
    - name: SPI OLEDs
      link: 08_spi_oleds.html
    - name: 'Project: Robot Dash on a Mono OLED'
      link: 09_project_robot_dash_mono.html
  - section: Colour with PicoGraphics
    content:
    - name: Meet PicoGraphics
      link: 10_meet_picographics.html
    - name: Colour, Pens and Memory
      link: 11_colour_pens_and_memory.html
    - name: PicoGraphics on Other Screens
      link: 12_picographics_on_other_screens.html
    - name: 'Project: Robot Dash in Colour'
      link: 13_project_robot_dash_colour.html
  - section: Summary
    content:
    - name: Summary and What's Next
      link: 14_summary.html
---
