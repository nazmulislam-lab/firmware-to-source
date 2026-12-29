"""Reading and writing a board, against a stand-in for the Uno's bootloader."""
import pytest

from unflash import avr, usb


class Board:
    """Optiboot, as far as we use it. It only listens after a reset."""
    def __init__(self, flash=b"", sig=usb.SIGNATURE, break_page=None):
        self.flash = bytearray(flash.ljust(0x8000, b"\xff"))
        self.sig, self.break_page = sig, break_page
        self.out, self.addr, self.awake, self._dtr = b"", 0, False, True
        self.closed = False

    rts = False
    timeout = 0

    @property
    def dtr(self):
        return self._dtr

    @dtr.setter
    def dtr(self, v):
        self.awake |= v and not self._dtr
        self._dtr = v

    def reset_input_buffer(self):
        self.out = b""

    def close(self):
        self.closed = True

    def read(self, n):
        r, self.out = self.out[:n], self.out[n:]
        return r

    def write(self, b):
        if not self.awake:
            return
        assert b[-1] == 0x20
        c, r = b[0], b""
        if c == 0x75:
            r = self.sig
        elif c == 0x55:
            self.addr = 2 * int.from_bytes(b[1:3], "little")
        elif c == 0x74:
            r = bytes(self.flash[self.addr:self.addr + int.from_bytes(b[1:3], "big")])
        elif c == 0x64:
            n = int.from_bytes(b[1:3], "big")
            assert self.addr + n <= usb.APP_END, "would overwrite the bootloader"
            self.flash[self.addr:self.addr + n] = b[4:4 + n]
            if self.addr == self.break_page:
                self.flash[self.addr] ^= 1
        elif c == 0x51:
            self.awake = False
        self.out += b"\x14" + r + b"\x10"


quiet = lambda s: None


def test_read(tmp_path):
    code = bytes(range(256)) * 9 + b"ab"
    b = Board(code)
    usb.read(tmp_path / "x.hex", link=b, say=quiet)
    assert avr.read_hex((tmp_path / "x.hex").read_text()) == code
    assert b.closed and not b.awake


def test_write_keeps_the_old_program(tmp_path):
    old, new = b"old program!" * 50, b"new" * 500
    b = Board(old)
    (tmp_path / "n.hex").write_text(avr.write_hex(new))
    usb.write(tmp_path / "n.hex", link=b, say=quiet)
    assert b.flash[:len(new)] == new
    kept = next(tmp_path.glob("board-before-*.hex"))
    assert avr.read_hex(kept.read_text()) == old


def test_write_notices_a_bad_page(tmp_path):
    (tmp_path / "n.hex").write_text(avr.write_hex(bytes(1000)))
    with pytest.raises(usb.UsbError, match="difference"):
        usb.write(tmp_path / "n.hex", link=Board(b"x" * 100, break_page=256), say=quiet)


def test_other_chip_is_left_alone(tmp_path):
    with pytest.raises(usb.UsbError, match="ATmega328P"):
        usb.read(tmp_path / "x.hex", link=Board(sig=b"\x1e\x98\x01"), say=quiet)


def test_blank_board(tmp_path):
    with pytest.raises(usb.UsbError, match="empty"):
        usb.read(tmp_path / "x.hex", link=Board(), say=quiet)


def simulated(board):
    """Stands in for listening: runs what is in the board's memory in the simulator."""
    from unflash import check

    def listen(port=None):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as d:
            h, s = Path(d) / "f.hex", Path(d) / "s"
            h.write_text(avr.write_hex(bytes(board.flash[:usb.APP_END]).rstrip(b"\xff") + b"\xff\xff"))
            s.write_text("")
            check.runner()
            ev = check.run(h, s, 5_000_000)["U"]
        out, line = [], ""
        for t, c in ev:
            line += chr(int(c))
            if line.endswith("\r\n"):
                out.append((t / 1e6, line.strip()))
                line = ""
        return out
    return listen


def test_selftest(tmp_path, fw):
    from unflash import selftest
    mine = b"my precious program" * 300
    b, said = Board(mine), []

    def on(f):
        def g(path, port=None, say=quiet, **k):
            b.closed = False
            f(path, link=b, say=quiet, **k)
        return g
    fw("Knob")          # skips without a compiler
    assert selftest.run(None, tmp_path, said.append, on(usb.read), on(usb.write), simulated(b)), said
    assert bytes(b.flash) == Board(mine).flash
    assert (tmp_path / "recovered.ino").exists() and not (tmp_path / "your-program.hex").exists()


def test_selftest_puts_the_program_back_after_trouble(tmp_path, fw):
    from unflash import selftest
    fw("Knob")
    b = Board(b"my precious program" * 300)
    before = bytes(b.flash)

    def deaf(port=None):
        raise usb.UsbError("silence")
    with pytest.raises(usb.UsbError, match="silence"):
        selftest.run(None, tmp_path, quiet, lambda p, port, say: usb.read(p, link=b, say=quiet), lambda p, port, say, **k: usb.write(p, link=b, say=quiet, **k), deaf)
    assert bytes(b.flash) == before


def test_differ():
    from unflash.selftest import differ
    a = [(0.0, "START"), (1.0, "x"), (2.0, "END")]
    assert differ(a, a) is None
    assert differ(a, [(0.0, "START"), (1.0, "y"), (2.0, "END")])
    assert differ(a, [(0.0, "START"), (1.5, "x"), (2.0, "END")])
    assert differ(a, a[:2])
