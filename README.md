# unflash: Arduino firmware back into a sketch

You still have the board, or a `.hex` file, but the source code is gone. unflash reads the machine code of an **Arduino
Uno** and writes a sketch you can read, change and upload again. Then it builds that sketch and runs it next to the
original in a simulator, to tell you whether the two do the same thing.

![demo](docs/demo.gif)

It runs on your own computer and uses no AI model: the same firmware always gives the same sketch.

> **Status: early.** Tested on 123 programs in a simulator. It has not been tried on a physical board yet.

## Try it

You need Python 3.12 or newer, the `avr-gcc` compiler and, for the comparison, the simavr simulator. On Debian or Ubuntu:

```
sudo apt install gcc-avr avr-libc gcc libsimavr-dev libelf-dev
git clone https://github.com/nazmulislam-lab/firmware-to-source && cd firmware-to-source
python3 -m unflash setup                             # fetches the Arduino core
python3 -m unflash source firmware.hex -o sketch.ino
```

To copy the firmware off an Uno first, plug in its USB cable (`pip install pyserial`):

```
python3 -m unflash read firmware.hex
```

The [manual](docs/manual.md) explains every command and how to read the result.

## What comes back, and what cannot

- **The logic comes back**: `setup()`, `loop()`, your functions, `if`s and loops, text, tables, and calls such as
  `digitalWrite`, `analogRead`, `Serial.println`, `tone` or `attachInterrupt`. The compiler dissolves many of those into
  the surrounding code; unflash recognises them and puts them back.
- **Names and comments do not.** They are never stored in the chip. You get `var1` and `function2` and rename them.
- It is *a* source for the firmware, not *the* source. `map(x, 0, 1023, 0, 255)` comes back as `x * 255 / 1023`.

## How well does it work?

Every program below was compiled with the Arduino IDE's settings and turned back into a sketch without looking at its
source. The sketch was then rebuilt and compared with the original for 4 simulated seconds under each of four sets of
inputs (everything off, everything on, and two sets of random button presses, dials and typed text).

| Programs | Recompile | Behave the same | Of those, byte for byte identical | Same on the very first try |
|---|---|---|---|---|
| Arduino's official examples (65) | 65 | 64 | 13 | used for development |
| SparkFun Inventor's Kit (16) | 16 | 13 | 2 | 11 |
| Seeed Grove Starter Kit (11) | 11 | 9 | 2 | 10 |
| Freenove Starter Kit (31) | 31 | 29 | 6 | 29 |

The last column is the honest one for new firmware: how many worked before unflash had ever seen that collection, in a
shorter test (1.2 seconds, three sets of inputs). Bugs found there were fixed afterwards, so the other columns are no
longer "unseen" results. Many starter kit sketches are small and resemble the official examples, so expect worse on
large or unusual firmware.

Of the 8 that differ, the ones we looked into differ in timing: rebuilt code is never cycle for cycle the same, so a
button press of a few milliseconds can fall between two readings, or a display that is redrawn as fast as possible
drifts by about 1%.

**"Same" is evidence, not proof.** The simulator only shows what the test inputs trigger. unflash prints how much of the
program actually ran during the comparison, and small timing differences (3 ms plus 1%) are accepted. When we broke
programs on purpose, one small change at a time, the check caught 105 of 173 changes. Most of the rest were in code that
never ran, or changed timing by less than the tolerance. Only "byte for byte identical" is proof.

## Limits

- Arduino Uno and other ATmega328P boards at 16 MHz only. No Mega, ESP32, ARM or PIC.
- Made for firmware built by the Arduino IDE (avr-gcc 7.3, its normal settings). Other compilers will work less well.
- Library code outside the Arduino core (displays, servos, sensors) comes back as plain code, not as library calls.
- Sketches that use `String` a lot work, but show some of its insides and are harder to read.
- Chips locked against reading stay locked. unflash does not try to get around that.

Use it on firmware you own or have permission to examine.

## Tried it? Tell us

Results from real boards are what this project needs most, good or bad. Please
[open an issue](https://github.com/nazmulislam-lab/firmware-to-source/issues/new) with the board, your operating system,
the first lines of the recovered sketch and what went wrong. Attach the `.hex` file only if it is yours to share: it can
contain passwords and other text from the program.

## Hardware rule

Real boards are connected **by USB cable only**. No separate programmer, no debug probe, no jumper wires or other cables.
Reading, writing and testing all go through the Uno's own USB bootloader. `python3 -m unflash selftest` does the whole
round trip on a real board and puts your program back afterwards.

## Related work

- [Ghidra](https://github.com/NationalSecurityAgency/ghidra) reads AVR code and produces C-like text for a person to
  study. It does not aim to give you a sketch that compiles.
- [MCU Reconstruction IDE](https://github.com/ergotism/Arduino_reverse_engin) is an active project with close goals and
  more chips. Its README describes exact assembler round trips and evidence-based sketch generation, and says it does not
  automatically restore the readable sketch from a HEX file.
- [simavr](https://github.com/buserror/simavr) is the simulator behind the comparison.

- [HexToIno](https://github.com/kitsada3418/hextoino) has a similar name but another purpose: it stores the HEX inside an
  `.ino` file and does not translate it.

If you know of something that already does this, please open an issue; we would like to compare.

## Tests

`pip install pytest && python3 -m pytest` builds small sketches, takes them apart and checks that they still do the same.
It needs `avr-gcc` and the simulator.

The sketches in `tests/sketches` are our own. The kit examples above are not included here, because their licences belong
to their makers.

## Licence

[MIT](LICENSE) for the code in this repository. Things it works with keep their own licences: the Arduino core that
`setup` downloads is LGPL, and the simavr simulator you install is GPL v3. `unflash/sigs.json` holds instruction patterns
measured from compiled Arduino core (LGPL) and avr-libc (BSD style) functions, used only to recognise them.
