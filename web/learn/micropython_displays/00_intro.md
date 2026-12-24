---
layout: lesson
title: MicroPython Displays - OLEDs, SPI Screens and PicoGraphics
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/00_intro.jpg
date: 2026-12-09
next: 01_how_small_displays_work.html
description: Put a screen on your Raspberry Pi Pico, from a tiny mono OLED to a colour
  Pico Display Pack, while you build a status screen for a robot
percent: 6
duration: 5
quiz_total: 48
date_updated: 2026-12-09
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


![Course Cover Image]({{page.cover}}){:class="cover"}

---

{% include youtubeplayer.html id="K0X4W09tiEA" %}

In this video I add an OLED display to a MicroPython project, step by step. This course picks up from there and goes further: more screens, faster drawing, and colour.

By the end of this lesson you will be able to say what this course covers, what kit you need, and how the Robot Dash project grows from lesson to lesson.

---

## Overview

Ahoy there makers! A robot with a screen feels alive. It can show you what it's thinking, how far away the wall is, and whether its battery is about to give up. In this course we'll put a screen on a Raspberry Pi Pico and learn what is really going on behind `show()`.

We start with the cheap 0.96 inch **SSD1306 OLED** that every maker has in a drawer, wired over **I2C**. We'll learn MicroPython's `framebuf` drawing toolkit properly, make icons and smooth animation, and then meet the screens that catch people out: the 1.3 inch **SH1106** that pretends to be an SSD1306, and the 7-pin **SPI** OLEDs. Then we step up to colour with Pimoroni's **PicoGraphics** library and a **Pico Display Pack**.

One project runs all the way through: **Robot Dash**, a little status screen for a robot. It has a face whose eyes blink and look around, a distance bar and number, and an uptime and battery line. A potentiometer stands in for a distance sensor, so you don't need anything fancy. We build it on a mono OLED first, move it to SPI without changing the drawing code, and finish with a three-page colour version you flip through with buttons.

---

## Course Content

- How small displays work: OLED, LCD, e-paper and LED matrices, framebuffers and memory
- I2C or SPI for a screen, with the maths that decides it
- Wiring an SSD1306, finding its address and installing the driver
- Drawing with framebuf: shapes, text, polygons and the Robot Dash face
- Icons and bitmaps, with an in-page pixel painter
- Animation, frame timing and looking after an OLED so it doesn't burn in
- The SH1106 trap, and how to drive 1.3 inch OLEDs properly
- SPI OLEDs, and why the same drawing code still works
- Project: Robot Dash on a mono OLED
- Meet PicoGraphics: Pimoroni's firmware, pens, text and buttons
- Colour, pen types and how much RAM each one costs
- PicoGraphics on other screens: Unicorns, e-ink, round LCDs and OLEDs
- Project: Robot Dash in colour on a Pico Display Pack

---

## Key Results

After completing this course, you will:

- Explain how code, a framebuffer, a bus and a driver chip work together to light pixels
- Work out how much RAM a screen needs and how long a frame takes to send
- Wire SSD1306 and SH1106 OLEDs over I2C and SPI, and fix the usual faults
- Draw shapes, text, bitmaps and smooth animation with framebuf
- Use PicoGraphics for colour screens, choosing pens, fonts and pen types with care
- Build Robot Dash twice: once on a mono OLED and once in colour

---

## What you'll need

- A Raspberry Pi Pico, Pico W, Pico 2 or Pico 2 W, and a USB cable
- Thonny or [Snakie](/learn/snakie_getting_started/) to run MicroPython
- A 0.96 inch 128x64 **SSD1306 I2C OLED** (the four-pin kind)
- A 10k **potentiometer** (our pretend distance sensor), a breadboard and jumper wires
- Optional: a 7-pin **SPI SSD1306 OLED** for lesson 8, and a 1.3 inch **SH1106 OLED** for lesson 7
- For lessons 10 to 13: a **Pimoroni Pico Display Pack** (1.14 inch, 240x135) and Pimoroni's MicroPython firmware, which lesson 10 shows you how to install

---

## How the course works

Each lesson opens with what you'll be able to do by the end, explains one idea with code you can run, and then adds a piece to Robot Dash. Every lesson ends with **Try it Yourself** exercises, **Common Issues** and a short quiz.

Many lessons have **Snakie boxes**: code you can run right here in the page with the **Run** button. They draw into a framebuffer and print the picture as text, so you can try the ideas with no hardware at all. Code blocks that start with `from machine import ...` are full programs for your Pico. Short snippets that only show one line of a bigger program are marked as such and have no Run button.

We'll use the same pins all the way through: I2C on **GP4 (SDA)** and **GP5 (SCL)**, the SPI OLED on SPI1 (**GP10, GP11, GP12, GP13, GP14**) and the potentiometer on **GP26**.

### Before you start

These help:

- [Learn MicroPython](/learn/micropython/) for the basics of Python on the Pico
- [MicroPython GPIO](/learn/micropython_gpio/) for pins and buttons
- [Talking to the World - Working with I2C and SPI](/learn/i2c_spi/) for how the two buses work. We use them here but don't re-teach them
- [MicroPython Projects](/learn/micropython_projects/) has a gentler first look at an OLED, if you'd like to warm up

> **Teachers**: this course suits learners aged 14 and up (KS4 and beyond) who have done some MicroPython. Allow 45 to 60 minutes per lesson. One kit per pair works well: a Pico, an SSD1306 OLED, a potentiometer and a breadboard. Lessons 1, 2, 4, 5, 6 and 11 can be done with no hardware at all, using the in-page Snakie boxes and widgets, so you can run them in a computer room before the kit arrives. The Pico Display Pack lessons need one Pack per pair, or one on the visualiser for the class to watch.
