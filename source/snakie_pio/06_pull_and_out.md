---
title: Sending Data with pull and out
description: Send 32-bit words from Python with put, take them with pull, and shift them out to a pin one bit at a time
layout: lesson
type: page
cover: /learn/snakie_pio/assets/banners/06_pull_and_out.jpg
date_updated: 2026-12-09
---

![Course Cover Image]({{page.cover}}){:class="cover"}

---

By the end of this lesson you will be able to send data from Python to a state machine with `put()`, take it in the program with `pull()`, and shift it out to a pin with `out()`.

---

## Python decides, PIO does

So far our programs did the same thing forever. Real jobs need Python to say *what* to do: which colour, which byte, how far. Python sends 32-bit words into the state machine's **TX FIFO**, and the program takes them out when it's ready.

Our robot gets a status light that can blink any pattern Python chooses. Each pattern is a 32-bit number: a 1 bit means "on" for one time slot, a 0 bit means "off".

```python
import rp2
from machine import Pin
from time import sleep


@rp2.asm_pio(out_init=rp2.PIO.OUT_LOW, out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def pattern():
    pull()                     # wait for a 32-bit pattern from Python
    set(x, 31)                 # 32 bits to show
    label("bit")
    out(pins, 1)   [31]        # next bit to the LED
    nop()          [31]
    nop()          [31]
    jmp(x_dec, "bit")


sm = rp2.StateMachine(0, pattern, freq=2000, out_base=Pin(15))
sm.active(1)

HEARTBEAT = 0b101                                   # two quick blinks
SOS = 0b00000101010001110111011100010101           # ... --- ...

for i in range(3):
    sm.put(HEARTBEAT)
sm.put(SOS)
sleep(8)
sm.active(0)
```

---

## The new pieces

**`sm.put(value)`** (Python) adds a 32-bit word to the TX FIFO. The FIFO holds four words. If it's full, `put()` waits until there's room, so Python can't get too far ahead.

**`pull()`** (PIO) moves the oldest word from the TX FIFO into the **OSR**, the output shift register. If the FIFO is empty, the state machine waits right there until Python puts something.

**`out(pins, 1)`** shifts one bit out of the OSR onto the out pins. `out(pins, 4)` would shift four bits onto four pins. `out()` can also shift bits into X, Y and other places, such as `out(x, 8)`.

**`out_init=rp2.PIO.OUT_LOW`** and **`out_base=Pin(15)`** work just like `set_init` and `set_base`, but for `out()`.

**`out_shiftdir=rp2.PIO.SHIFT_RIGHT`** says which end of the OSR bits come out of. Shift right sends the lowest bit first, so `0b101` gives on, off, on, then 29 offs. The default is `SHIFT_LEFT`, which sends the highest bit first.

Each bit slot is `out [31]` + two `nop() [31]` + `jmp` = 97 cycles, about 48.5 ms at 2,000 Hz. A whole pattern takes 32 slots, about 1.55 seconds, then the program wraps back to `pull()` for the next one.

---

## Waiting, in the workbench

Open the program and press **Step through it**, then **Step** once. The machine stops at `pull()`, and the workbench says why:

![The workbench waiting at pull with the TX FIFO empty, offering a green Put 0x05 button](/learn/snakie_pio/assets/pull_waiting.jpg){:class="img-fluid w-100"}

*Waiting: the TX FIFO is empty, so pull() has nothing to take. Put a value in to carry on.* The green button offers **Put 0x05**: the workbench read your Python and found the first value your own code puts, `HEARTBEAT`. Press it, then step. You'll see 0x05 go into the TX FIFO, then into the OSR, and the OSR's "bits sent" count climb as `out()` shifts them to GP15.

![The pattern program running: the OSR shows bits being sent and GP15 follows them on the timing diagram](/learn/snakie_pio/assets/pattern_running.jpg){:class="img-fluid w-100"}

You can also type any value into the **Put** box: a number (`72`, `0x48`, `0b1001000`) or a single character in quotes (`"H"`).

---

## On a real Pico

Run it with the LED on GP15. You'll see three heartbeats (two quick blinks each), then SOS in Morse code. Python puts all four patterns in under a millisecond and then just sleeps, while the state machine works through them one at a time.

---

## Try it Yourself

1. **Your own pattern:** design a 32-bit pattern for "battery low", say three short blinks then a long one, and put it.
2. **Faster slots:** remove one `nop() [31]` and work out the new slot length. Check it by measuring on the timing diagram.
3. **Shift left:** change `SHIFT_RIGHT` to `SHIFT_LEFT` and step through `HEARTBEAT`. Why does the LED now stay dark for most of the pattern?
4. **Challenge:** drive two LEDs (GP15 and GP16) from one program with `out(pins, 2)`. You'll need `out_init=(rp2.PIO.OUT_LOW, rp2.PIO.OUT_LOW)` for two pins, and only 16 slots per word.

---

## Common Issues

**Problem**: The program does nothing at all.
**Solution**: Make sure Python calls `sm.put()` after `sm.active(1)`.
**Why**: `pull()` waits for data. A state machine stuck at `pull()` looks exactly like a broken one, which is why the workbench tells you it's waiting.

**Problem**: Python freezes on `sm.put()`.
**Solution**: That's the TX FIFO full. Put fewer values at once, or check `sm.tx_fifo()` (how many words are waiting) before putting.
**Why**: The FIFO holds four words, and `put()` waits for space rather than losing data.

**Problem**: The pattern plays back to front.
**Solution**: Check `out_shiftdir`.
**Why**: `SHIFT_RIGHT` sends bit 0 first; `SHIFT_LEFT` sends bit 31 first.

---

## Check your understanding

{% quiz %}
? What does `pull()` do when the TX FIFO is empty?
- [ ] Takes the value 0
- [x] Waits until Python puts a value
- [ ] Ends the program
> A blocking pull stalls the state machine until there's data.

? With `out_shiftdir=rp2.PIO.SHIFT_RIGHT`, which bit of the word comes out first?
- [x] Bit 0, the lowest
- [ ] Bit 31, the highest
- [ ] Bit 16, the middle
> Shift right sends the lowest bit first. Shift left (the default) sends the highest first.

? How many words can wait in the TX FIFO?
- [ ] 1
- [x] 4
- [ ] 32
> Four 32-bit words. Lesson 8 shows how to join the FIFOs to get eight in one direction.

? What does `out(pins, 1)` take its bit from?
- [ ] The X register
- [x] The OSR
- [ ] The TX FIFO directly
> `pull()` moves a word from the FIFO into the OSR, and `out()` shifts bits out of the OSR.
{% endquiz %}
