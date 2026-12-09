---
layout: lesson
title: Wiring an SSD1306
author: Kevin McAleer
type: page
cover: /learn/micropython_displays/assets/banners/03_wiring_an_ssd1306.jpg
date: 2026-12-09
previous: 02_i2c_or_spi_for_a_screen.html
next: 04_drawing_with_framebuf.html
description: Wire a 0.96 inch SSD1306 I2C OLED to the Pico, find its address, install
  the driver from micropython-lib and say hello
percent: 24
duration: 6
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

By the end of this lesson you will be able to wire an SSD1306 OLED to the Pico over I2C, find its address, install the driver and put text on the screen.

---

## Wiring

The 0.96 inch SSD1306 module has four pins. We use I2C bus 0 on GP4 and GP5, the same pins as the [MicroPython Projects](/learn/micropython_projects/) course, so you can move projects between the two.

| OLED pin | Pico pin | Physical pin |
|---|---|---|
| GND | GND | 38 |
| VCC | 3V3(OUT) | 36 |
| SCL | GP5 | 7 |
| SDA | GP4 | 6 |
{:class="table table-single"}

```mermaid
flowchart LR
    subgraph Pico
        V["3V3 OUT, pin 36"]
        G["GND, pin 38"]
        S5["GP5, pin 7"]
        S4["GP4, pin 6"]
    end
    subgraph OLED["SSD1306 OLED"]
        OV["VCC"]
        OG["GND"]
        OC["SCL"]
        OD["SDA"]
    end
    V --- OV
    G --- OG
    S5 --- OC
    S4 --- OD
```

Read the labels on **your** module before you plug in. Different sellers put VCC and GND in different orders, and getting them backwards can kill the display in a second. Use 3V3, not VBUS: the Pico's pins are 3.3 V, and so should the screen's logic be.

> **Teachers**: the most common breakage in class is VCC and GND swapped, because two modules that look the same have the pins in a different order. Ask pairs to show you the wiring before they plug in the USB cable. The thin header pins on these modules also bend and snap easily, so push them into the breadboard straight down and pull them out the same way, never by the screen.

---

## Find the address

Before installing anything, check the Pico can see the screen. Save this as `scan.py` and run it:

```python
from machine import Pin, I2C

i2c = I2C(0, scl=Pin(5), sda=Pin(4), freq=400_000)

devices = i2c.scan()
if devices:
    for address in devices:
        print("Found a device at", hex(address))
else:
    print("Nothing found: check the four wires")
```

Most SSD1306 modules answer at **0x3c**. Some answer at **0x3d**.

Now look at the back of the module. You may see "0x78" or "0x7A" printed by a little resistor, which looks nothing like 0x3C. Both are right. An I2C address is 7 bits long, and on the wire it's sent shifted left one place with a read/write bit tacked on the end. Some makers print that 8-bit form:

{% capture snakie_code %}# The label on the back often shows the 8-bit form of the address
for label in (0x78, 0x7A):
    print(hex(label), "on the label is", hex(label >> 1), "in MicroPython")
{% endcapture %}
{% include snakie.html code=snakie_code name="address_label.py" view="code" %}

Shift right one bit and you get the 7-bit address MicroPython uses: 0x78 is 0x3C, 0x7A is 0x3D.

---

## Install the driver

MicroPython doesn't include an SSD1306 driver, but the official **micropython-lib** has one. Any of these three ways puts `ssd1306.py` on your Pico:

1. **mpremote** on your computer, with the Pico plugged in: `mpremote mip install ssd1306`
2. **On a Pico W or Pico 2 W**, after connecting it to Wi-Fi, in the REPL: `import mip` then `mip.install("ssd1306")`
3. **By hand**: download `ssd1306.py` from [micropython-lib on GitHub](https://github.com/micropython/micropython-lib/tree/master/micropython/drivers/display/ssd1306), open it in Thonny and choose **File, Save as, Raspberry Pi Pico**, keeping the name `ssd1306.py`

In Snakie you can also search for `ssd1306` in the **Packages** panel. Type `import ssd1306` in the REPL to check: no error means it's there.

---

## What the driver gives you

We read the driver's source so you don't have to guess. Its main class is:

`SSD1306_I2C(width, height, i2c, addr=0x3C, external_vcc=False)`

| Method | Does |
|---|---|
| `show()` | Sends the framebuffer to the screen |
| `poweroff()` / `poweron()` | Switches the panel off and on. The picture in RAM is kept |
| `contrast(n)` | Brightness, 0 to 255 |
| `invert(1)` | White on black becomes black on white. `invert(0)` puts it back |
| `rotate(1)` | Flips the picture 180 degrees, for a screen mounted upside down. `rotate(0)` puts it back |
{:class="table table-single"}

The big one isn't in the table: the `SSD1306_I2C` object **is** a `framebuf.FrameBuffer`. The class is built on top of it, using the MONO_VLSB layout the chip expects. So every framebuf drawing call works on it directly, which is what the next lesson is all about.

---

## Hello, Robot Dash

Save this as `hello.py` and run it:

```python
from machine import Pin, I2C
from ssd1306 import SSD1306_I2C

i2c = I2C(0, scl=Pin(5), sda=Pin(4), freq=400_000)
display = SSD1306_I2C(128, 64, i2c)   # add addr=0x3D if your scan found 0x3d

display.fill(0)                        # clear the framebuffer
display.text("Robot Dash", 24, 20, 1)  # 10 letters x 8 pixels = 80 wide
display.text("online", 40, 36, 1)
display.rect(0, 0, 128, 64, 1)         # a border round the edge
display.show()                         # nothing appears until this line
```

"Robot Dash" is 10 characters, each 8 pixels wide, so it's 80 pixels across. To centre it, start at (128 - 80) / 2 = 24.

---

## Try it Yourself

1. Add `display.invert(1)` at the end. Then try `display.rotate(1)`.
2. Make a loop that sets `display.contrast()` to 0, 64, 128 and 255 with a second's pause between each. Can you see the difference?
3. **Challenge:** write a `centre_text(display, text, y)` function that works out the x position from `len(text)` and draws the text in the middle of the screen.

---

## Common Issues

**Problem**: The scan prints "Nothing found".
**Solution**: Check SDA goes to GP4 and SCL to GP5, and that VCC and GND are on 3V3 and GND. Check the code says `scl=Pin(5), sda=Pin(4)`.
**Why**: Swapped SDA and SCL look exactly like an empty bus.

**Problem**: `OSError: [Errno 5] EIO` when creating the display.
**Solution**: Use the address the scan found, for example `SSD1306_I2C(128, 64, i2c, addr=0x3D)`.
**Why**: The driver talks to 0x3C unless you tell it otherwise, and nothing answers there.

**Problem**: `ImportError: no module named 'ssd1306'`.
**Solution**: Install the driver with one of the three methods above, onto the Pico itself.
**Why**: MicroPython can only import files that are on the board.

**Problem**: Only the top half of the screen works, or the picture is stretched.
**Solution**: You probably have a 128x32 module. Use `SSD1306_I2C(128, 32, i2c)`.
**Why**: The driver needs the real size to lay out the buffer.

---

## Check your understanding

{% quiz %}
? The label on the back of your OLED says 0x78. What address does `i2c.scan()` report?
- [ ] 0x78
- [x] 0x3c
- [ ] 0xF0
> 0x78 is the 8-bit form. Shift it right one bit and you get the 7-bit address, 0x3C.

? Why do framebuf calls such as `rect()` work on an `SSD1306_I2C` object?
- [ ] The driver copies each one by hand
- [x] The driver class is built on framebuf.FrameBuffer
- [ ] MicroPython adds them at runtime
> SSD1306_I2C is a FrameBuffer, so it has every framebuf method, plus show() and the screen controls.

? Which pin should power the OLED?
- [x] 3V3(OUT), pin 36
- [ ] VBUS, pin 40
- [ ] GP4
> 3V3 matches the Pico's 3.3 V logic.
{% endquiz %}
