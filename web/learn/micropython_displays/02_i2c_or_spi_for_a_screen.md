---
layout: lesson
title: I2C or SPI for a Screen?
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/02_i2c_or_spi_for_a_screen.jpg
date: 2026-12-09
previous: 01_how_small_displays_work.html
next: 03_wiring_an_ssd1306.html
description: Why bandwidth matters for screens, the frame-time maths for I2C and SPI,
  pin counts, and a table to help you choose
percent: 18
duration: 7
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

By the end of this lesson you will be able to work out how long a frame takes to send over I2C or SPI, and choose the right bus for a screen.

---

## Screens are hungry

Most sensors send a handful of bytes: a temperature, a distance. A screen is different. Every time you call `show()`, the whole framebuffer goes down the wire, and if you're animating you want to do that many times a second. So for screens, the question is **bandwidth**: how many bytes per second the bus can move.

We won't re-teach how I2C and SPI work here. If you want the details of addresses, clocks and chip selects, [Working with I2C and SPI](/learn/i2c_spi/) covers them. Here we just need two facts:

- **I2C** shares two wires between many devices. Each byte takes **9 clock pulses** (8 data bits and an acknowledge bit), and the clock is slow: 100 kHz or 400 kHz.
- **SPI** gives each device its own select wire, sends 8 clocks per byte with no acknowledge, and the clock can run at many MHz.

```mermaid
flowchart TB
    subgraph I2C["I2C: 4 wires"]
        P1["Pico"] -- "SDA (data)" --> O1["OLED at 0x3C"]
        P1 -- "SCL (clock)" --> O1
    end
    subgraph SPI["SPI: 7 pins"]
        P2["Pico"] -- "SCK clock (D0)" --> O2["OLED"]
        P2 -- "MOSI data (D1)" --> O2
        P2 -- "CS, DC, RES" --> O2
    end
```

---

## The frame-time maths

Let's time a full frame on the SSD1306 OLED over I2C. The buffer is 1,024 bytes, plus an address byte and a control byte, so about 1,026 bytes per frame. Run it:

{% capture snakie_code %}# How long does one full SSD1306 frame take over I2C?

frame_bytes = 1024 + 2        # 128x64 / 8, plus address and control bytes
clocks_per_byte = 9           # 8 data bits + 1 acknowledge bit on I2C
i2c_hz = 400_000              # 400 kHz "fast mode", the SSD1306's rated top speed

bits = frame_bytes * clocks_per_byte
seconds = bits / i2c_hz
print("I2C frame:", bits, "clocks =", round(seconds * 1000, 1), "ms")
print("Best case:", int(1 / seconds), "frames per second")

# Now a 320x240 colour screen at 16 bits per pixel
colour_bytes = 320 * 240 * 2  # 153,600 bytes
print("Colour frame over I2C:", round(colour_bytes * 9 / i2c_hz, 2), "s")

# The same colour frame over SPI: 8 clocks per byte
for spi_hz in (10_000_000, 40_000_000):
    ms = colour_bytes * 8 / spi_hz * 1000
    print("Colour frame over SPI at", spi_hz // 1_000_000, "MHz:", round(ms), "ms")
{% endcapture %}
{% include snakie.html code=snakie_code name="frame_time.py" view="code" %}

What the numbers say:

- A mono OLED frame over I2C takes about **23 ms**, so you can't go much faster than about **40 frames per second**, and Python's own drawing time cuts that further. That's plenty for a robot face.
- The SSD1306 datasheet rates its I2C interface at **400 kHz**. Many modules work faster if you set `freq=1_000_000`, but that's outside the spec, so if yours glitches, go back to 400 kHz.
- A 320x240 colour frame over 400 kHz I2C would take about **3.5 seconds**. Nobody wants a screen that repaints like a slow fax. Over SPI at 10 MHz it takes about 123 ms, and at 40 MHz about 31 ms. That's why colour screens use SPI: Pimoroni drive theirs at tens of MHz.

---

## Counting pins

Speed costs wires. The four-pin I2C OLED needs **VCC, GND, SCL and SDA**, and SCL and SDA can be shared with other I2C sensors. The 7-pin SPI OLED needs **GND, VCC, D0 (SCK), D1 (MOSI), RES, DC and CS**: five signal pins that are its own.

| | I2C OLED | SPI OLED |
|---|---|---|
| Wires to the Pico | 4 (2 of them signals) | 7 (5 of them signals) |
| Shares pins with other devices | Yes, by address | Only SCK and MOSI. CS, DC and RES are its own |
| Typical clock | 400 kHz | 10 MHz or more |
| Full 128x64 frame | About 23 ms | Under 1 ms on the wire |
| Talks back (can you scan for it?) | Yes, `i2c.scan()` finds it | No, the screen never replies |
{:class="table table-single"}

---

## Choosing

| Your project | Pick | Why |
|---|---|---|
| A mono status screen, a few updates a second | I2C | Two signal wires, shares the bus with sensors |
| Fast animation or a game on a mono OLED | SPI | More frames per second, smoother scrolling |
| Any colour screen bigger than a stamp | SPI | I2C can't move colour frames fast enough |
| Few free pins on the Pico | I2C | Only two signal pins, already shared |
| E-paper | Usually SPI, but speed hardly matters | The glass takes seconds to refresh anyway |
{:class="table table-single"}

---

## Robot Dash progress

Robot Dash redraws a few times a second, mostly to blink and move the eyes. 23 ms per frame over I2C leaves lots of time, so we'll start on the four-pin I2C OLED. In lesson 8 we'll move it to SPI and measure the difference ourselves.

---

## Try it Yourself

1. Change `i2c_hz` to 100 kHz (the I2C "standard mode") and see what happens to the frame rate.
2. Work out the frame time for a 128x32 OLED over I2C at 400 kHz.
3. **Challenge:** Robot Dash only changes its eyes most of the time. If you could send only the top half of the screen, how many frames per second could you get? (Lesson 7 shows a driver that does exactly this.)

---

## Common Issues

**Problem**: The OLED glitches or shows garbage after you raised the I2C speed.
**Solution**: Go back to `freq=400_000`.
**Why**: 400 kHz is the speed the SSD1306 is rated for. Faster may work on one module and fail on the next, or with longer wires.

**Problem**: Animation looks jerky even over SPI.
**Solution**: Time your drawing code as well as `show()`. Lesson 6 shows how.
**Why**: Python drawing lots of shapes can take longer than sending the frame.

**Problem**: You can't find the SPI screen with a scan.
**Solution**: Test it by drawing something and calling `show()`.
**Why**: SPI has no addresses and no reply, so there's nothing to scan for.

---

## Check your understanding

{% quiz %}
? Why does each I2C byte take 9 clock pulses?
- [ ] There is a start bit and 8 data bits
- [x] There are 8 data bits and an acknowledge bit
- [ ] The ninth pulse resets the screen
> The receiver pulls SDA low on the ninth clock to say "got it".

? About how long would a 320x240 16-bit colour frame take over 400 kHz I2C?
- [ ] 23 ms
- [ ] 0.35 s
- [x] 3.5 s
> 153,600 bytes x 9 clocks / 400,000 is about 3.5 seconds, which is why colour screens use SPI.

? What does pin D0 on a 7-pin SPI OLED do?
- [x] It's the SPI clock, SCK
- [ ] It's data line 0 for an 8-bit parallel bus
- [ ] It's the chip select
> On these modules D0 is SCK and D1 is MOSI. The labels are confusing, but that's what they are.
{% endquiz %}
