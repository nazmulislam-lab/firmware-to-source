"""Talk to an Arduino Uno over its USB cable and nothing else: the board's own bootloader reads and writes the program memory.

The bootloader (Optiboot) speaks a small part of the STK500 protocol at 115200 baud. Opening the port and pulling DTR
resets the board, which starts the bootloader for about a second."""
import time
from pathlib import Path

from .avr import read_hex, write_hex

PAGE = 128
APP_END = 0x7E00            # the bootloader lives above this
SIGNATURE = b"\x1e\x95\x0f"  # ATmega328P


class UsbError(Exception):
    pass


def find_port():
    from serial.tools import list_ports
    ps = [p for p in list_ports.comports() if p.vid is not None]
    known = [p for p in ps if p.vid in (0x2341, 0x2A03, 0x1A86, 0x0403, 0x10C4)] or ps      # Arduino and the usual USB chips on copies
    if not known:
        raise UsbError("no Arduino found. Plug the Uno in with its USB cable, close the Serial Monitor, and try again.")
    if len(known) > 1:
        raise UsbError("several boards are plugged in; pick one with --port: " + ", ".join(p.device for p in known))
    return known[0].device


class Uno:
    def __init__(self, port=None, link=None):
        if link is None:
            try:
                import serial
            except ImportError:
                raise UsbError("this needs pyserial: pip install pyserial")
            try:
                link = serial.Serial(port or find_port(), 115200, timeout=0.5)
            except serial.SerialException as e:
                raise UsbError(f"cannot open the port ({e}). Is the Serial Monitor still open?")
        self.link = link

    def __enter__(self):
        s = self.link
        for _ in range(5):
            s.dtr = s.rts = False
            time.sleep(0.1)
            s.dtr = s.rts = True            # the board restarts into its bootloader
            time.sleep(0.15)
            s.reset_input_buffer()
            for _ in range(4):
                s.write(b"\x30\x20")
                if s.read(2) == b"\x14\x10":
                    s.timeout = 1
                    time.sleep(0.05)
                    s.reset_input_buffer()
                    sig = self.ask(b"\x75", 3)
                    if sig != SIGNATURE:
                        self.__exit__()
                        raise UsbError(f"this chip says it is {sig.hex()}, not the Uno's ATmega328P (1e950f)")
                    self.ask(b"\x50")
                    return self
        s.close()
        raise UsbError("the board does not answer. Is it an Uno, and is the Serial Monitor closed?")

    def __exit__(self, *_):
        try:
            self.ask(b"\x51")
        except UsbError:
            pass
        self.link.close()

    def ask(self, cmd, n=0):
        self.link.write(cmd + b"\x20")
        r = self.link.read(n + 2)
        if len(r) != n + 2 or r[0] != 0x14 or r[-1] != 0x10:
            raise UsbError(f"the board stopped answering (got {r.hex() or 'nothing'})")
        return r[1:-1]

    def at(self, a):
        self.ask(b"\x55" + (a // 2).to_bytes(2, "little"))

    def read_page(self, a, n=PAGE):
        self.at(a)
        return self.ask(b"\x74" + n.to_bytes(2, "big") + b"F", n)

    def write_page(self, a, data):
        self.at(a)
        self.ask(b"\x64" + len(data).to_bytes(2, "big") + b"F" + data)


def dump(u, say):
    out = b""
    for a in range(0, APP_END, PAGE):
        out += u.read_page(a)
        if a % 0x1000 == 0:
            say(f"  read {a // 1024} of {APP_END // 1024} KB")
    out = out.rstrip(b"\xff")
    if not out:
        raise UsbError("the program memory reads as empty: the board is blank or locked against reading")
    return out + b"\xff" * (len(out) % 2)


def read(path, port=None, say=print, link=None):
    with Uno(port, link) as u:
        code = dump(u, say)
    Path(path).write_text(write_hex(code))
    say(f"saved {len(code)} bytes to {path}")


def listen(port=None, first="START", last="END", seconds=25, link=None):
    """Restart the board and note what it prints at 9600 baud: [(seconds since the first line, text)]."""
    if link is None:
        import serial
        link = serial.Serial(port or find_port(), 9600, timeout=0.2)
    s, got, buf, begin = link, [], b"", time.monotonic()
    try:
        s.dtr = s.rts = False
        time.sleep(0.1)
        s.reset_input_buffer()
        s.dtr = s.rts = True
        while time.monotonic() - begin < seconds:
            buf += s.read(1)
            if buf.endswith(b"\n"):
                now, line = time.monotonic(), buf.decode("ascii", "replace").strip()
                buf = b""
                if line.endswith(first):        # bytes from before the restart may be stuck to it
                    got = [(now, first)]
                elif got:
                    got.append((now, line))
                    if line == last:
                        return [(t - got[0][0], l) for t, l in got]
    finally:
        s.close()
    raise UsbError(f"the board did not print everything it should in {seconds} seconds")


def write(path, port=None, say=print, link=None, backup=True, pad=0):
    code = read_hex(Path(path).read_text())
    if len(code) > APP_END:
        raise UsbError("this firmware is too big for an Uno with a bootloader")
    with Uno(port, link) as u:
        if backup:          # what is on the board now may be the only copy
            try:
                old = dump(u, lambda s: None)
            except UsbError as e:
                if "reads as empty" not in str(e):
                    raise
            else:
                b = Path(path).with_name(time.strftime("board-before-%Y%m%d-%H%M%S.hex"))
                b.write_text(write_hex(old))
                say(f"what was on the board is kept in {b}")
        code = code.ljust(pad, b"\xff")          # pad also wipes what a longer program left behind
        pages = [(a, code[a:a + PAGE].ljust(PAGE, b"\xff")) for a in range(0, len(code), PAGE)]
        for a, p in pages:
            u.write_page(a, p)
        for a, p in pages:
            if u.read_page(a) != p:
                raise UsbError(f"reading back shows a difference at {a:#x}; write it again")
    say(f"wrote {len(code)} bytes and read them back to be sure")
