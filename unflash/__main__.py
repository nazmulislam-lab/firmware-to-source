"""unflash: turn an Arduino Uno's machine code back into a sketch.

  python3 -m unflash setup                          fetch what is needed to rebuild sketches
  python3 -m unflash read  fw.hex  [--port PORT]    copy the firmware off an Uno, over its USB cable
  python3 -m unflash source fw.hex [-o out.ino]     firmware to sketch, rebuilt and compared with the original
  python3 -m unflash compare a.hex b.hex            do two firmwares behave the same?
  python3 -m unflash build  my.ino -o my.hex        sketch to firmware
  python3 -m unflash write  fw.hex [--port PORT]    put a firmware on an Uno, over its USB cable
  python3 -m unflash selftest       [--port PORT]   the whole round trip on a real Uno; the board gets its old program back
"""
import argparse
import sys
import tempfile
from pathlib import Path

from . import avr, build, check, selftest, usb
from .program import Unsupported
from .sketch import analyse, decompile_hex

LEVELS = {
    "identical": "PROVEN: building this sketch gives back the original machine code, byte for byte.",
    "same": "CHECKED: rebuilt and run side by side with the original in a simulator; pins, serial and EEPROM matched.",
    "order": "CHECKED, with a remark: every pin did the same, but pins that change within microseconds of each other swapped order.",
    "different": "WARNING: this builds, but it did not behave exactly like the original in the simulator. First difference:",
    "built": "REBUILT, NOT COMPARED: this compiles, but it was not compared with the original, because",
    "nobuild": "WARNING: this does not compile yet. Use it for reading only.",
    "unchecked": "NOT CHECKED: this was not rebuilt or compared with the original.",
}


# the readable way first; if something goes wrong, closer to the machine code
TRIES = [("", {}), (" again, with memory kept in one piece", {"flat": True}), (" again, without recognising inlined library code", {"idioms": False})]


def coverage(hexfile, covs):
    """How much of the user's own code ran during the comparison."""
    prog, _, lifters = analyse(avr.read_hex(Path(hexfile).read_text()))
    ins = {a for e in lifters for a in prog.funcs[e].insns}
    ran = {a for a in ins if any(c[a // 2] for c in covs)}
    return len(ran), len(ins)


def attempt(hexfile, work, seconds, covs, **how):
    """One try at a sketch. Returns (level, text, remark)."""
    text = decompile_hex(Path(hexfile).read_text(), **how)
    ino = work / "s.ino"
    ino.write_text(text)
    try:
        new = build.build(ino, work)
    except build.BuildError as e:
        return "nobuild", text, next((l.split("error: ")[-1] for l in str(e).splitlines() if "error" in l), "")
    a, b = avr.read_hex(Path(hexfile).read_text()), avr.read_hex(new.read_text())
    if a[:len(b)] == b and (len(a) == len(b) or len(a) >= 0x7000):       # a full read of a chip has old leftovers and the bootloader behind it
        return "identical", text, ""
    try:
        bad = [d for _, d, _ in check.check(hexfile, new, int(seconds * 1e6), cov=covs) if d]
    except check.NoSimulator as e:
        return "built", text, str(e)
    if not bad:
        return "same", text, ""
    if all(d == check.PIN_ORDER for d in bad):
        return "order", text, ""
    return "different", text, next(d for d in bad if d != check.PIN_ORDER)


def source(hexfile, seconds=3.0, checked=True, say=lambda s: None):
    """The best sketch we can make of a firmware: (level, text, remark, (instructions run, instructions))."""
    if not checked:
        return "unchecked", decompile_hex(Path(hexfile).read_text()), "", None
    order, best, err = ["identical", "same", "order", "built", "different", "nobuild"], None, None
    covs = []
    with tempfile.TemporaryDirectory() as d:
        for note, how in TRIES:
            say("rebuilding and comparing" + note)
            try:
                r = attempt(hexfile, Path(d), seconds, covs, **how)
            except Unsupported:
                raise
            except Exception as e:
                err = e
                continue
            if best is None or order.index(r[0]) < order.index(best[0]):
                best = r
            if best[0] in order[:4]:
                break
        if best is None:
            raise Unsupported(f"something in it confuses this version ({type(err).__name__}: {err})")
    return (*best, coverage(hexfile, covs) if covs else None)


def header(name, level, remark, cov):
    out = [f"Recovered from {name} by unflash. Names and comments are not stored in a chip, so they are invented here.", "", LEVELS[level]]
    if remark:
        out.append("  " + remark)
    if cov and level not in ("identical", "built", "nobuild"):
        out.append(f"The comparison ran {100 * cov[0] // max(cov[1], 1)}% of this program's own code. The rest was translated but not exercised.")
    return "/*\n" + "".join(f"  {l}".rstrip() + "\n" for l in out) + "*/\n"


def main(argv=None):
    ap = argparse.ArgumentParser(prog="unflash", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["setup", "read", "source", "compare", "build", "write", "selftest"])
    ap.add_argument("files", nargs="*")
    ap.add_argument("-o", "--output")
    ap.add_argument("--port", help="the Uno's serial port; found by itself if only one is plugged in")
    ap.add_argument("--seconds", type=float, default=3.0, help="how long to simulate, per set of inputs (default 3)")
    ap.add_argument("--no-check", action="store_true", help="only translate; do not rebuild and compare")
    a = ap.parse_args(argv)
    say = lambda s: print(s, file=sys.stderr)
    need = {"setup": 0, "selftest": 0, "compare": 2}.get(a.command, 1)
    if len(a.files) != need:
        ap.error(f"{a.command} takes {need} file{'s' * (need != 1)}")
    try:
        if a.command == "setup":
            miss = build.setup()
            say("still missing: " + ", ".join(miss) if miss else f"ready; Arduino core in {build.CORE}")
            return bool(miss)
        if a.command == "selftest":
            return not selftest.run(a.port, a.output or "selftest", say=say)
        if a.command == "read":
            usb.read(a.files[0], a.port, say)
        elif a.command == "write":
            usb.write(a.files[0], a.port, say)
        elif a.command == "build":
            with tempfile.TemporaryDirectory() as d:
                h = build.build(a.files[0], d).read_text()
            Path(a.output or Path(a.files[0]).with_suffix(".hex")).write_text(h)
        elif a.command == "compare":
            r = check.check(*a.files, int(a.seconds * 1e6))
            for k, d, n in r:
                print(f"inputs {k}: {d or 'same'} ({n} events)")
            return any(d for _, d, _ in r)
        else:
            level, text, remark, cov = source(a.files[0], a.seconds, not a.no_check, say)
            text = header(Path(a.files[0]).name, level, remark, cov) + "\n" + text
            if a.output:
                Path(a.output).write_text(text)
            else:
                print(text, end="")
            say(LEVELS[level] + (" " + remark if remark else ""))
            return level in ("different", "nobuild")
    except Unsupported as e:
        say(f"cannot turn this back into source: {e}")
        return 2
    except (build.BuildError, check.NoSimulator, usb.UsbError, OSError, ValueError) as e:
        say(str(e))
        return 2


if __name__ == "__main__":
    sys.exit(int(main() or 0))
