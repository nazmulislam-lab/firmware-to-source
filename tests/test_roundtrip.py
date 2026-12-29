"""Firmware in, sketch out, firmware again: does it still do the same?"""
import random

import pytest

from unflash import avr, build, check
from unflash.__main__ import source
from unflash.program import Unsupported
from unflash.sketch import decompile_hex

ALL = ["Knob", "Morse", "Counter", "Thermo"]
US = 1_500_000


@pytest.mark.parametrize("name", ALL)
def test_behaves_the_same(fw, tmp_path, name):
    level, text, remark, cov = source(fw(name), 1.5)
    assert level in ("identical", "same"), remark
    assert cov is None or cov[0] > 0.5 * cov[1]


def test_reads_like_a_sketch(fw):
    t = decompile_hex(fw("Knob").read_text())
    for s in ("Serial.begin(9600)", "pinMode(9, OUTPUT)", "pinMode(2, INPUT_PULLUP)", "analogRead(A0)", "digitalRead(2)", "delay(10)", '"level = "', "millis()"):
        assert s in t
    t = decompile_hex(fw("Thermo").read_text())
    assert "* 0.8" in t and "28.5" in t and "delay(100)" in t


def test_multiplying_is_not_dividing(fw):
    """Both are 'call the body, then round' in the machine code; only the body tells them apart."""
    for op in "*/":
        text = "float a = 2, b = 3; void setup() { Serial.begin(9600); a = analogRead(A0); } void loop() { a = sin(a) %s b; Serial.print(a > 1 ? 'y' : 'n'); delay(50); }" % op
        t = decompile_hex(fw("m" + str(ord(op)), text).read_text())
        assert ("* var" in t or "* 3.0" in t) == (op == "*") and ("/ var" in t or "/ 3.0" in t) == (op == "/"), t


def test_display_gets_its_own_text(fw):
    """Print to something that is not Serial: a small display class with its own write()."""
    text = """
    struct Lamp : Print { byte pin; Lamp(byte p) : pin(p) {} size_t write(uint8_t c) { digitalWrite(pin, c & 1); digitalWrite(pin + 1, c >> 1 & 1); return 1; } } lamp(5);
    void setup() { pinMode(5, OUTPUT); pinMode(6, OUTPUT); Serial.begin(9600); }
    void loop() { lamp.print("abc"); lamp.print(millis() / 100); Serial.print("z"); delay(40); }"""
    h = fw("Lamp", text)
    t = decompile_hex(h.read_text())
    assert ': public Print' in t and '.print("abc")' in t
    assert source(h, 1.0)[0] in ("identical", "same", "order")


def test_chip_dump(fw):
    """What comes off a real board: the program, leftovers of an older one, and the bootloader."""
    code = avr.read_hex(fw("Knob").read_text())
    r = random.Random(1)
    full = code + bytes(r.randrange(256) for _ in range(5000))
    full = full.ljust(0x7E00, b"\xff") + bytes(r.randrange(256) for _ in range(512))
    assert decompile_hex(avr.write_hex(full)) == decompile_hex(fw("Knob").read_text())


def test_refuses_what_it_does_not_know():
    with pytest.raises(Unsupported):
        decompile_hex(avr.write_hex(bytes(4096)))


@pytest.mark.parametrize("old,new", [("delay(10)", "delay(40)"), ("0, 255", "0, 250"), ("== LOW", "== HIGH"), ("led = 9", "led = 10"), (">= 250", ">= 270"), ('"level = "', '"levels = "')])
def test_checker_notices(fw, old, new):
    """The comparison has to fail when the program really is different."""
    src = (build.Path(__file__).parent / "sketches/Knob.ino").read_text()
    assert old in src
    assert any(d for _, d, _ in check.check(fw("Knob"), fw("Knob", src.replace(old, new)), US))


def test_checker_accepts_itself(fw):
    assert not any(d for _, d, _ in check.check(fw("Knob"), fw("Knob"), US))


def test_tone(fw):
    """tone() is melted into the sketch by the optimiser, with its table of prescalers and its interrupt."""
    text = """
    void setup() { Serial.begin(9600); }
    void loop() { int v = analogRead(A0); tone(9, map(v, 0, 1023, 120, 1500), 10); Serial.println(v); delay(30); }"""
    h = fw("Tone", text)
    t = decompile_hex(h.read_text())
    assert "tone(9, " in t and "TIMER2" not in t and "OCR2A" not in t
    assert source(h, 1.0)[0] in ("identical", "same", "order")


def test_without_a_simulator(fw, monkeypatch):
    def none():
        raise check.NoSimulator("not here")
    monkeypatch.setattr(check, "runner", none)
    assert source(fw("Morse"), 1.0)[0] in ("identical", "built")
