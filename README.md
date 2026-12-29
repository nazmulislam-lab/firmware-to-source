# unflash: firmware to source

Turns the machine code on an Arduino Uno back into a sketch you can read, change and compile again.

**Work in progress.** Nothing here is ready to use yet.

## Hardware rule

Real boards are connected **by USB cable only**. No separate programmer, no debug probe, no jumper wires or other
cables. Reading a board, flashing it and testing it must all work through the Uno's own USB bootloader, and hardware
tests may only rely on serial output and the built-in LED.
