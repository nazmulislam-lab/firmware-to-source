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
