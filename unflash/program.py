"""Find the pieces of an avr-gcc firmware image: start-up code, initial RAM, functions and interrupt handlers."""
from .avr import BRANCHES, SKIPS, decode

VEC328 = [None, "INT0", "INT1", "PCINT0", "PCINT1", "PCINT2", "WDT", "TIMER2_COMPA", "TIMER2_COMPB", "TIMER2_OVF",
          "TIMER1_CAPT", "TIMER1_COMPA", "TIMER1_COMPB", "TIMER1_OVF", "TIMER0_COMPA", "TIMER0_COMPB", "TIMER0_OVF",
          "SPI_STC", "USART_RX", "USART_UDRE", "USART_TX", "ADC", "EE_READY", "ANALOG_COMP", "TWI", "SPM_READY"]


class Unsupported(Exception):
    """The firmware does something this version cannot turn back into source."""


class Func:
    def __init__(self, entry):
        self.entry = entry
        self.insns = {}
        self.calls = set()
        self.tails = set()
        self.name = None
        self.lib = None      # matched library function
        self.isr = None
        self.params = ()     # live-in argument registers
        self.rets = ()


class Program:
    def __init__(self, code):
        self.code = code
        self._dec = {}
        self.jt = {}         # address of a switch's jump -> (table word address, targets)
        self.hooks = {}      # variable holding the address of a function -> the interrupt handler that calls it
        self.vtables = {}    # address of a virtual table -> its write(uint8_t)
        self.start()
        self.discover()

    def insn(self, a):
        if a not in self._dec:
            self._dec[a] = decode(self.code, a)
        return self._dec[a]

    # -- start-up code -------------------------------------------------------------------------------------------
    def start(self):
        i = self.insn(0)
        if i is None or i.op not in ("jmp", "rjmp"):
            raise Unsupported("this does not start with an interrupt vector table, so it is not a normal AVR program")
        self.vecs = {}
        step = i.size
        reset = i.a
        n = 1
        targets = []
        while n < 26:
            v = self.insn(n * step)
            if v is None or v.op != i.op:
                break
            targets.append((n, v.a))
            n += 1
        if n != 26 or step != 4:
            raise Unsupported("the interrupt table is not the ATmega328P's; only the Uno's chip is supported so far")
        cnt = {}
        for _, t in targets:
            cnt[t] = cnt.get(t, 0) + 1
        bad = max(cnt, key=cnt.get)
        self.bad_isr = bad
        self.vecs = {VEC328[k]: t for k, t in targets if t != bad}
        # crt: walk straight on from reset, tracking ldi values
        self.data = (0x100, 0x100, 0)
        self.bss = (0x100, 0x100)
        self.ctors = []
        self.main = None
        a, r, calls = reset, {}, []
        seq = []
        while len(seq) < 200:
            k = self.insn(a)
            if k is None:
                raise Unsupported("the start-up code is not avr-gcc's")
            seq.append(k)
            if k.op == "ldi":
                r[k.a] = k.b
            elif k.op == "call":
                calls.append(k.a)
            elif k.op == "cpc" and self.insn(a + 2) and self.insn(a + 2).op == "brne":
                back = self.insn(a + 2).a
                b = self.insn(back)
                end = None
                for p in reversed(seq[:-1]):
                    if p.op == "cpi":
                        end = p.b | r.get(k.b, 0) << 8
                        break
                ops = [self.insn(x).op for x in range(back, a, 2)]
                if "lpm" in ops:
                    self.data = (r[26] | r[27] << 8, end, r[30] | r[31] << 8)
                elif "call" in ops or "sbiw" in ops:
                    pass
                elif "st" in ops:
                    self.bss = (r[26] | r[27] << 8, end)
                if "call" in ops:
                    hi, lo = r[29] << 8 | r[28], end
                    pc = hi
                    while pc > lo:
                        pc -= 1
                        self.ctors.append((self.code[2 * self._gs(pc)] | self.code[2 * self._gs(pc) + 1] << 8) * 2)
            if k.op == "jmp" and calls:
                break
            if k.op == "rjmp" or k.op == "jmp":
                a = k.a
            else:
                a += k.size
        self.crt = {k.addr for k in seq}
        if not calls:
            raise Unsupported("could not find main()")
        self.main = calls[-1]
        if self.bss[0] == 0x100 and self.bss[1] == 0x100:
            self.bss = (self.data[1], self.data[1])
        s, e, src = self.data
        self.ram_init = {s + i: self.code[src + i] for i in range(e - s)}
        self.ram_end = max(self.data[1], self.bss[1])

    @staticmethod
    def _gs(word):
        return word

    # -- functions -----------------------------------------------------------------------------------------------
    def discover(self):
        self.funcs = {}
        todo = [self.main, *self.ctors, *self.vecs.values(), *getattr(self, "extra", ())]
        entries = set(todo)
        while True:
            for e in list(entries):
                if e not in self.funcs:
                    self.funcs[e] = self.trace(e, entries)
            new = set()
            for f in self.funcs.values():
                new |= f.calls | f.tails
            if new <= entries:
                break
            entries |= new
            self.funcs = {}
        for v, t in self.vecs.items():
            self.funcs[t].isr = v

    def add_entry(self, e):
        """A function only reached through a pointer, such as an attachInterrupt handler."""
        self.extra = getattr(self, "extra", set()) | {e}
        self.discover()

    def printers(self, is_write):
        """Objects that can print, such as displays, have a table of functions in RAM: their own write(byte), then the core's
        write(buffer, size)."""
        w = lambda a: self.ram_init.get(a, 0) | self.ram_init.get(a + 1, 0) << 8
        for a in range(self.data[0], self.data[1] - 3):
            if 2 * w(a + 2) < len(self.code) and is_write(2 * w(a + 2)) and 0x1A * 4 <= 2 * w(a) < len(self.code) and self.insn(2 * w(a)):
                self.vtables[a] = 2 * w(a)

    def trace(self, entry, entries):
        f = Func(entry)
        todo = [entry]
        jumped = set()
        while todo:
            a = todo.pop()
            if a in f.insns:
                continue
            if a in entries and a != entry and a in jumped:      # a jump to another function is a tail call
                f.tails.add(a)
                continue
            i = self.insn(a)
            if i is None:
                raise Unsupported(f"undefined instruction at {a:#x}")
            f.insns[a] = i
            n = a + i.size
            if i.op == "call" and i.a == 0:      # call through a weak symbol that was never defined
                todo.append(n)
                continue
            if i.op in ("jmp", "rjmp") and self.is_tablejump(i.a):
                self.jt[a] = self.jump_table(f, a)
                todo += self.jt[a][1]
                continue
            if i.op in ("call", "rcall"):
                if i.a == n and i.op == "rcall":     # rcall .+0: makes room on the stack
                    todo.append(n)
                    continue
                f.calls.add(i.a)
                todo.append(n)
            elif i.op in ("jmp", "rjmp"):
                jumped.add(i.a)
                todo.append(i.a)
            elif i.op in BRANCHES:
                todo += [n, i.a]
            elif i.op in SKIPS:
                m = self.insn(n)
                todo += [n, n + (m.size if m else 2)]
            elif i.op in ("ret", "reti", "ijmp"):
                pass
            else:
                todo.append(n)
        return f

    def is_tablejump(self, a):
        ops = []
        for _ in range(7):
            i = self.insn(a)
            if i is None:
                return False
            ops.append(i.op)
            a += i.size
        return ops[:6] == ["add", "adc", "lpm", "lpm", "mov", "ijmp"]

    def jump_table(self, f, a):
        """The table behind avr-gcc's switch: bounds check, `subi/sbci Z, -table`, `jmp __tablejump2__`."""
        prev = {}
        for x, i in f.insns.items():
            if i.op in ("jmp", "rjmp"):
                prev[i.a] = x
        for x, i in f.insns.items():
            if i.op not in ("ret", "reti", "ijmp", "jmp", "rjmp"):
                prev[x + i.size] = x
        x, lo, hi, n, br = a, None, None, None, None
        for _ in range(60):
            x = prev.get(x)
            if x is None:
                break
            i = f.insns[x]
            if i.op == "sbci" and i.a == 31 and hi is None:
                hi = i.b
            elif i.op == "subi" and i.a == 30 and lo is None:
                lo = i.b
            elif i.op in ("brcc", "brcs", "brne", "breq") and br is None:
                br = i.op
            elif i.op == "cpi" and lo is not None:
                n = i.b
                break
        if lo is None or hi is None or n is None:
            raise Unsupported(f"indirect jump at {a:#x} that is not a plain switch statement")
        base = -(hi << 8 | lo) & 0xFFFF
        cnt = n if br in ("brcc", "brcs") else n + 1
        c = self.code
        return base, [(c[2 * (base + k)] | c[2 * (base + k) + 1] << 8) * 2 for k in range(cnt)]
