---
layout: lesson
title: Summary and What's Next
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/14_summary.jpg
date: 2026-12-09
previous: 13_project_robot_dash_colour.html
description: A recap of small displays with MicroPython, from framebuf on SSD1306
  and SH1106 OLEDs to colour with PicoGraphics, and where to go next
percent: 100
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

By the end of this lesson you will be able to look back over the whole course, check the key ideas in a final quiz, and pick a next project or course.

---

## What you've done

Well done, makers! You started with a bare Pico and a four-pin OLED and finished with a three-page colour dashboard. Along the way Robot Dash ran on four different screens, and its drawing code hardly changed.

```mermaid
flowchart LR
    A["Lessons 1-2: how screens work, I2C or SPI"] --> B["Lessons 3-6: SSD1306 and framebuf"]
    B --> C["Lesson 7: the SH1106 trap"]
    C --> D["Lessons 8-9: SPI and mono Robot Dash"]
    D --> E["Lessons 10-13: PicoGraphics and colour Robot Dash"]
```

---

## The big ideas

- **The framebuffer.** You draw into RAM, then `show()` or `update()` sends it. A blank screen nearly always means a missing `show()`.
- **Memory maths.** Width x height x bits per pixel / 8. A mono OLED is 1 KB, a 320x240 RGB565 screen is 150 KB, and that decides your pen type.
- **Bandwidth.** I2C at 400 kHz moves an OLED frame in about 23 ms. Colour needs SPI.
- **The chip matters more than the listing.** 1.3 inch "SSD1306" screens are usually SH1106s, and need their own driver.
- **Animation without sleeping.** `ticks_ms()`, `ticks_diff()` and a state machine keep the loop running while the eyes wait to blink.
- **Look after OLEDs.** Lower contrast, power off when idle, and move the picture a pixel now and then.
- **Draw functions take a display.** Put the screen setup in one place and the same drawing code runs on a real OLED, an SPI OLED, an SH1106 or Snakie's simulated screen. In PicoGraphics, `get_bounds()` does the same job for screen sizes.

| | framebuf drivers | PicoGraphics |
|---|---|---|
| Where it comes from | Stock MicroPython plus a driver file | Pimoroni's MicroPython firmware |
| Colours | Numbers: 0 and 1 on mono screens | Pens from `create_pen()` and `set_pen()` |
| Send the frame | `show()` | `update()` |
| Text | One 8x8 font | Bitmap fonts with `scale` |
| Best for | Cheap mono OLEDs | Pimoroni colour screens, e-ink and LED matrices |
{:class="table table-single"}

---

## What's Next

- [Talking to the World - Working with I2C and SPI](/learn/i2c_spi/) goes deeper into the two buses, datasheets and debugging
- [Snakie Sprites](/learn/snakie_sprites/) shows how to design animated pixel art for these screens with a sprite editor
- [MicroPython Projects](/learn/micropython_projects/) puts an OLED into a full gadget with sensors, sound and Wi-Fi
- [Intermediate MicroPython](/learn/intermediate_micropython/) covers classes, modules and asyncio, handy for bigger display programs
- [MicroPython Robotics](/learn/micropython_robotics/) builds the robot that Robot Dash was always meant to ride on

---

## Try it Yourself

1. Give Robot Dash a real sensor: swap the potentiometer for a distance sensor and change only `read_distance_cm()`.
2. Mount the mono Robot Dash on a robot and power it from the robot's battery.
3. **Challenge:** put both versions together. Show the face on an SSD1306 OLED and the gauge on a Display Pack at the same time, choosing I2C pins that don't clash with the Pack.

---

## Common Issues

**Problem**: You've forgotten which driver a screen needs.
**Solution**: Check the chip: SSD1306 uses `ssd1306.py`, SH1106 uses robert-hh's `sh1106.py`, and Pimoroni screens use PicoGraphics.
**Why**: The driver chip, not the screen size or the shop listing, decides the driver.

**Problem**: Code from an old tutorial fails on new firmware.
**Solution**: Look for `fill_ellipse()` (use `ellipse(..., True)`) and Hershey fonts like `"sans"` (use `"bitmap8"`).
**Why**: Some calls never existed, and some were removed in later firmware.

---

## Check your understanding

{% quiz %}
? Your new OLED shows nothing at all, but `i2c.scan()` finds it. What's the first thing to check?
- [x] That the program calls show() after drawing
- [ ] That it's an SPI screen
- [ ] The pen type
> Drawing only changes the framebuffer. Nothing appears until it's sent.

? Which screen most likely needs the SH1106 driver?
- [ ] A 0.96 inch 128x64 OLED
- [x] A 1.3 inch 128x64 OLED
- [ ] A 240x135 colour LCD
> Most 1.3 inch 128x64 OLEDs use the SH1106, whatever the listing says.

? Why do colour screens use SPI rather than I2C?
- [ ] SPI uses fewer wires
- [x] A colour frame is far too big to send quickly at I2C speeds
- [ ] I2C can't send colour
> A 320x240 16-bit frame would take about 3.5 seconds over 400 kHz I2C.

? What makes Robot Dash's drawing code work on several different screens?
- [ ] Each screen has its own copy of the code
- [x] The drawing functions take the display as an argument, and only the setup lines know which screen it is
- [ ] MicroPython converts it automatically
> Keep screen setup in one place and pass the display in.
{% endquiz %}
