"""The whole round trip on a real Uno, with nothing but its USB cable.

Keeps what is on the board, puts a test sketch on it, listens to it, reads the machine code back off the chip, turns
that into a sketch, builds it, puts the result on the board, listens again, and puts the old program back."""
import tempfile
from pathlib import Path

from . import avr, build, usb

SKETCH = r"""
const int primes[] = {2, 3, 5, 7, 11, 13};
unsigned long checksum = 1;

void blinkTimes(int n, int ms) {
  for (int i = 0; i < n; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(ms);
    digitalWrite(LED_BUILTIN, LOW);
    delay(ms);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(9600);
  Serial.println("START");
  for (int i = 0; i < 6; i++) {
    checksum = checksum * 31 + primes[i];
    Serial.print("prime ");
    Serial.print(primes[i]);
    Serial.print(" checksum ");
    Serial.println(checksum);
    blinkTimes(i % 3 + 1, 100);
  }
  for (int d = 0; d <= 90; d += 30) {
    Serial.print("sin ");
    Serial.println(sin(d * 0.0174533), 3);
    delay(250);
  }
  Serial.println("END");
}

void loop() {
  digitalWrite(LED_BUILTIN, millis() / 500 % 2);
}
"""


def differ(a, b, slack=0.15):
    """First difference between two recordings. USB delivers text in lumps, so times are only good to a tenth of a second."""
    for (t, x), (u, y) in zip(a, b):
        if x != y:
            return f"it printed {y!r} where the original printed {x!r}"
        if abs(t - u) > slack + 0.02 * t:
            return f"{x!r} came at {u:.2f} s instead of {t:.2f} s"
    return None if len(a) == len(b) else "one of them printed more lines"


def run(port=None, out="selftest", say=print, read=usb.read, write=usb.write, listen=usb.listen):
    from .__main__ import LEVELS, header, source
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    kept = out / "your-program.hex"
    if kept.exists():
        raise usb.UsbError(f"{kept} is left from an earlier test. It may be the only copy of a program: put it back with 'write', or move it, first.")
    (out / "test.ino").write_text(SKETCH)
    with tempfile.TemporaryDirectory() as d:        # built first: nothing on the board is touched if this fails
        test = build.build(out / "test.ino", d).read_text()
    (out / "test.hex").write_text(test)
    say("1/7 keeping what is on the board now")
    try:
        read(kept, port, lambda s: None)
        say(f"    saved in {kept}")
    except usb.UsbError as e:
        if "reads as empty" not in str(e):
            raise
        say("    the board is empty, nothing to keep")
    used = len(avr.read_hex(test))
    ok = None
    try:
        say("2/7 loading the test sketch")
        write(out / "test.hex", port, say=lambda s: None, backup=False)
        say("3/7 listening to it (the LED blinks)")
        first = listen(port)
        say("4/7 reading its machine code back off the chip")
        read(out / "from-chip.hex", port, lambda s: None)
        say("5/7 turning machine code into a sketch, and building that")
        level, text, remark, cov = source(out / "from-chip.hex", say=lambda s: None)
        (out / "recovered.ino").write_text(header("from-chip.hex", level, remark, cov) + "\n" + text)
        say(f"    {LEVELS[level]} {remark}".rstrip())
        with tempfile.TemporaryDirectory() as d:
            (out / "recovered.hex").write_text(build.build(out / "recovered.ino", d).read_text())
        used = max(used, len(avr.read_hex((out / "recovered.hex").read_text())))
        say("6/7 loading the rebuilt sketch and listening again")
        write(out / "recovered.hex", port, say=lambda s: None, backup=False)
        second = listen(port)
        (out / "printed.txt").write_text("".join(f"{t:7.2f}  {x:32}{u:7.2f}  {y}\n" for (t, x), (u, y) in zip(first, second)))
        ok = differ(first, second)
    finally:
        if kept.exists():
            say("7/7 putting your program back")
            try:
                write(kept, port, say=lambda s: None, backup=False, pad=used)
            except Exception:
                say(f"    THIS FAILED. Your program is safe in {kept}; put it back with: python3 -m unflash write {kept}")
                raise
            kept.rename(out / "your-program-restored.hex")
    say(f"PASSED on the real board: {len(first)} lines and their timing are the same before and after." if ok is None else f"FAILED on the real board: {ok}")
    say(f"everything is in the folder {out}")
    return ok is None
