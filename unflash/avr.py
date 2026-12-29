"""AVR (avr5 / avr6) machine code: Intel HEX reader and instruction decoder. No dependencies."""
from collections import namedtuple

# op, a, b: operands. Branch and call targets are absolute byte addresses.
Insn = namedtuple("Insn", "addr op a b size")


def read_hex(text):
    mem, base = {}, 0
    for n, line in enumerate(text.split(), 1):
        if not line.startswith(":"):
            raise ValueError(f"line {n}: not an Intel HEX record")
        rec = bytes.fromhex(line[1:])
        if sum(rec) & 0xFF:
            raise ValueError(f"line {n}: bad checksum")
        cnt, addr, typ, data = rec[0], rec[1] << 8 | rec[2], rec[3], rec[4:-1]
        if cnt != len(data):
            raise ValueError(f"line {n}: bad length")
        if typ == 0:
            for i, x in enumerate(data):
                mem[base + addr + i] = x
        elif typ == 1:
            break
        elif typ == 2:
            base = int.from_bytes(data, "big") << 4
        elif typ == 4:
            base = int.from_bytes(data, "big") << 16
    if not mem:
        raise ValueError("no data in HEX file")
    out = bytearray(b"\xff" * (max(mem) + 1))
    for a, x in mem.items():
        out[a] = x
    return bytes(out)


def write_hex(code, start=0):
    out = []
    for i in range(0, len(code), 16):
        c, a = code[i:i + 16], start + i
        rec = bytes([len(c), a >> 8, a & 255, 0]) + c
        out.append(":" + (rec + bytes([-sum(rec) & 255])).hex().upper())
    return "\n".join(out + [":00000001FF", ""])


_RR = {0x04: "cpc", 0x08: "sbc", 0x0C: "add", 0x10: "cpse", 0x14: "cp", 0x18: "sub", 0x1C: "adc",
       0x20: "and", 0x24: "eor", 0x28: "or", 0x2C: "mov"}
_IMM = {3: "cpi", 4: "sbci", 5: "subi", 6: "ori", 7: "andi", 14: "ldi"}
_ONE = {0: "com", 1: "neg", 2: "swap", 3: "inc", 5: "asr", 6: "lsr", 7: "ror", 10: "dec"}
_BRS = ["brcs", "breq", "brmi", "brvs", "brlt", "brhs", "brts", "brie"]
_BRC = ["brcc", "brne", "brpl", "brvc", "brge", "brhc", "brtc", "brid"]
_PTR = {0x1: "Z+", 0x2: "-Z", 0x9: "Y+", 0xA: "-Y", 0xC: "X", 0xD: "X+", 0xE: "-X"}
_ZERO = {0x9508: "ret", 0x9518: "reti", 0x9588: "sleep", 0x9598: "break", 0x95A8: "wdr", 0x95C8: "lpm0",
         0x9409: "ijmp", 0x9509: "icall", 0x95E8: "spm", 0x9419: "eijmp", 0x9519: "eicall"}


def decode(code, addr):
    """Decode one instruction at a byte address. Returns None for an undefined opcode."""
    if addr + 1 >= len(code):
        return None
    w = code[addr] | code[addr + 1] << 8

    def I(op, a=None, b=None, size=2):
        return Insn(addr, op, a, b, size)

    def w2():
        return code[addr + 2] | code[addr + 3] << 8 if addr + 3 < len(code) else 0

    d5, r5 = w >> 4 & 31, (w >> 5 & 16) | (w & 15)
    hi = w >> 12
    if w == 0:
        return I("nop")
    if w >> 8 == 1:
        return I("movw", (w >> 4 & 15) * 2, (w & 15) * 2)
    if w >> 8 == 2:
        return I("muls", 16 + (w >> 4 & 15), 16 + (w & 15))
    if w >> 8 == 3:
        return I({0: "mulsu", 1: "fmul", 2: "fmuls", 3: "fmulsu"}[(w >> 6 & 2) | (w >> 3 & 1)], 16 + (w >> 4 & 7), 16 + (w & 7))
    if hi < 3 and (w >> 8 & 0xFC) in _RR:
        return I(_RR[w >> 8 & 0xFC], d5, r5)
    if hi in _IMM:
        return I(_IMM[hi], 16 + (w >> 4 & 15), (w >> 4 & 0xF0) | (w & 15))
    if hi in (8, 10):  # ldd / std with displacement
        q = (w >> 8 & 0x20) | (w >> 7 & 0x18) | (w & 7)
        p = "Y" if w & 8 else "Z"
        return I("std" if w & 0x200 else "ldd", d5, (p, q))
    if w in _ZERO:
        return I(_ZERO[w])
    if w >> 9 in (0x48, 0x49):
        st, m = w >> 9 & 1, w & 15
        if m == 0:
            return I("sts" if st else "lds", d5, w2(), 4)
        if m in _PTR:
            return I("st" if st else "ld", d5, _PTR[m])
        if m == 15:
            return I("push" if st else "pop", d5)
        if not st and m in (4, 5):
            return I("lpm", d5, "Z+" if m & 1 else "Z")
        if not st and m in (6, 7):
            return I("elpm", d5, "Z+" if m & 1 else "Z")
        return None
    if w >> 9 == 0x4A:
        m = w & 15
        if w & 0xFF0F == 0x9408:
            return I("bclr" if w & 0x80 else "bset", w >> 4 & 7)
        if m in _ONE:
            return I(_ONE[m], d5)
        if m in (12, 13, 14, 15):
            t = ((w >> 3 & 0x3E) | (w & 1)) << 16 | w2()
            return I("jmp" if m < 14 else "call", t * 2, None, 4)
        return None
    if w >> 8 in (0x96, 0x97):
        return I("adiw" if w >> 8 == 0x96 else "sbiw", 24 + (w >> 3 & 6), (w >> 2 & 0x30) | (w & 15))
    if w >> 8 in (0x98, 0x99, 0x9A, 0x9B):
        return I({0x98: "cbi", 0x99: "sbic", 0x9A: "sbi", 0x9B: "sbis"}[w >> 8], (w >> 3 & 31) + 0x20, w & 7)
    if w >> 10 == 0x27:
        return I("mul", d5, r5)
    if hi == 11:
        io = ((w >> 5 & 0x30) | (w & 15)) + 0x20
        return I("out" if w & 0x800 else "in", d5, io)
    if hi in (12, 13):
        k = w & 0xFFF
        k -= (k & 0x800) << 1
        return I("rjmp" if hi == 12 else "rcall", (addr + 2 + 2 * k) % max(len(code), 0x8000 if len(code) <= 0x8000 else 0x40000))
    if hi == 15:
        k = w >> 3 & 127
        k -= (k & 64) << 1
        t, s, x = addr + 2 + 2 * k, w & 7, w >> 10 & 3
        if x == 0:
            return I(_BRS[s], t)
        if x == 1:
            return I(_BRC[s], t)
        if not w & 8:
            return I(("bld", "bst")[w >> 9 & 1] if x == 2 else ("sbrc", "sbrs")[w >> 9 & 1], d5, s)
    return None


BRANCHES = set(_BRS + _BRC)
SKIPS = {"cpse", "sbrc", "sbrs", "sbic", "sbis"}
