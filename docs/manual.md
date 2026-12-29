# unflash manual

## 1. Get the firmware

**From a board.** Plug the Uno in with its USB cable, close the Arduino Serial Monitor, and run

```
python3 -m unflash read firmware.hex
```

This only reads; the board keeps its program. If several boards are plugged in, add `--port COM5` or
`--port /dev/ttyACM0`. Keep this file safe: it may be the only copy of your program.

**From a file.** Any Intel HEX file for the Uno works, such as the one the Arduino IDE exports.

## 2. Turn it into a sketch

```
python3 -m unflash source firmware.hex -o sketch.ino
```

This takes from a few seconds to a minute. The first lines of the sketch tell you how far to trust it:

| It says | It means |
|---|---|
| PROVEN | Building this sketch gives back the original machine code, byte for byte. |
| CHECKED | Rebuilt and run next to the original in a simulator. Pins, serial and EEPROM matched. |
| CHECKED, with a remark | As above, but two pins that change within microseconds of each other swapped order. |
| REBUILT, NOT COMPARED | It compiles, but the simulator is not installed. |
| WARNING: did not behave exactly like the original | The first difference is shown. Often this is only timing, so read it before you give up. |
| WARNING: does not compile yet | Use it for reading only. |

Below that is the share of the program that ran during the comparison. "74%" means the other 26% was translated but never
exercised. `--seconds 10` simulates for longer, `--no-check` skips the comparison.

## 3. Make it yours

1. Rename things. `var2` that goes into `analogWrite(9, var2)` is probably a brightness level.
2. Change one small thing at a time and compare again:

```
python3 -m unflash build sketch.ino -o new.hex
python3 -m unflash compare firmware.hex new.hex
```

What you may see in a recovered sketch:

- `kept_v1`, `kept_frame`: values that stay alive from `setup()` into `loop()`.
- `goto`: a jump that did not fit an `if` or a loop.
- `(long)`, `(byte)`: conversions the compiler made on its own. Many can go once you know the numbers are small.
- `memory[...]`: unflash could not split the memory into variables and kept it in one piece.

## 4. Put it on a board

Upload `sketch.ino` with the Arduino IDE as usual, or run

```
python3 -m unflash write new.hex
```

`write` first saves what is on the board as `board-before-<date>.hex`, then writes and reads everything back to be sure.

**Before you connect motors, heaters or mains power, test the rebuilt program without them.** A match in a simulator is
not a safety check.

## 5. Test everything on a real Uno

```
python3 -m unflash selftest
```

You need an Uno and its USB cable, nothing else. Unplug anything attached to its pins. The test takes about two minutes:

1. saves the program that is on the board,
2. loads a test sketch and records what it prints,
3. reads the machine code back off the chip and turns it into a sketch,
4. builds that, loads it, and records again,
5. compares the two recordings, and puts your program back.

It ends with PASSED or FAILED. Everything it made is in the folder `selftest`. EEPROM is not touched.

## When something goes wrong

| Message | What to do |
|---|---|
| no Arduino found | Try another USB cable; some only charge. Close the Serial Monitor. |
| the board does not answer | Check that it is an Uno, and close any program that uses the port. |
| this chip says it is ... | Not an ATmega328P. Other chips are not supported. |
| the program memory reads as empty | The chip is blank, or locked by its maker. |
| cannot turn this back into source | The firmware uses something unflash does not know. Please open an issue. |

## Installing

- **Linux:** see the README. If the Arduino IDE is installed, its compiler is found by itself.
- **Mac and Windows:** the parts that turn firmware into a sketch are plain Python and look for the Arduino IDE's compiler,
  but this has not been tried yet, and the comparison needs simavr, which is easiest on Linux (or WSL on Windows).
