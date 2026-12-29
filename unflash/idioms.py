"""Recognise Arduino calls that the compiler dissolved into the surrounding code, and put the calls back.

Each rule replaces a group of statements by one call that does exactly the same thing.
"""
import struct

from .chip import pin_of
from .emit import split_addr, walk
from .expr import E, byte, cat, cmp, const, is_c, lo, mk, raw, subst
from .lift import Block, S, Summary
from .structure import succs

SREG = 0x5F
TRUE = raw("const", 0, 1)
# pwm pin -> (timer control register, bit, compare register, its width)
PWM = {6: (0x44, 7, 0x47, 1), 5: (0x44, 5, 0x48, 1), 9: (0x80, 7, 0x88, 2), 10: (0x80, 5, 0x8A, 2), 11: (0xB0, 7, 0xB3, 1), 3: (0xB0, 5, 0xB4, 1)}
BAUDS = (300, 600, 1200, 2400, 4800, 9600, 14400, 19200, 28800, 31250, 38400, 57600, 74880, 115200, 230400, 250000, 460800, 500000, 1000000, 2000000)


class Fake:
    """Stands in for a matched library function when the call was found inline."""
    helper = None
    binds = {}

    def __init__(self, name, params, ret):
        self.name, self.params, self.ret = name, params, ret


U8 = lambda n: {"n": n, "t": "unsigned char", "w": 1, "r": [0]}
SIG = {
    "millis": ([], ["long unsigned int", 4]), "pinMode": ([U8("pin"), U8("mode")], ["void", 0]),
    "digitalWrite": ([U8("pin"), U8("val")], ["void", 0]), "digitalRead": ([U8("pin")], ["int", 2]),
    "analogRead": ([U8("pin")], ["int", 2]), "analogWrite": ([U8("pin"), {"n": "val", "t": "int", "w": 2, "r": [0]}], ["void", 0]),
    "delayMicroseconds": ([{"n": "us", "t": "unsigned int", "w": 2, "r": [0]}], ["void", 0]),
    "pulseIn": ([U8("pin"), U8("state"), {"n": "timeout", "t": "long unsigned int", "w": 4, "r": [0]}], ["long unsigned int", 4]),
    "delay": ([{"n": "ms", "t": "long unsigned int", "w": 4, "r": [0]}], ["void", 0]),
    "_ZN14HardwareSerial5beginEmh": ([{"n": "baud", "t": "long unsigned int", "w": 4, "r": [0]}, {**U8("config")}], ["void", 0]),
    "_ZN5Print5printEli": ([{"n": "n", "t": "long int", "w": 4, "r": [0]}, {"n": "base", "t": "int", "w": 2, "r": [0]}], ["unsigned int", 2]),
    "_ZN5Print5printEii": ([{"n": "n", "t": "int", "w": 2, "r": [0]}, {"n": "base", "t": "int", "w": 2, "r": [0]}], ["unsigned int", 2]),
}


def apply(G):
    for n, (ps, ret) in SIG.items():
        s = Summary()
        s.lib = Fake(n, ps, ret)
        if n in ("strlen", "memcpy"):
            s.lib.asm = 1
        G.summ["api:" + n] = s
    for lf in G.l.values():
        keep, out = snapshot(lf.blocks), {a: {**o, "r": list(o["r"])} for a, o in lf.out.items()}
        Rules(G, lf).run()
        if any(s.kind == "digits" for b in lf.blocks.values() for s in b.stmts):
            lf.blocks, lf.out = keep, out       # half a number printer is no use: leave it as it was
            lf.order()
            Rules(G, lf, False).run()


SIG["_ZN5Print11printNumberEmh"] = ([{"n": "n", "t": "long unsigned int", "w": 4, "r": [0]}, U8("base")], ["unsigned int", 2])
SIG["_ZN5Print5printEdi"] = ([{"n": "n", "t": "double", "w": 4, "r": [0]}, {"n": "digits", "t": "int", "w": 2, "r": [0]}], ["unsigned int", 2])
SIG["_ZN5Print5printEPKc"] = ([{"n": "str", "t": "const char*", "w": 2, "r": [0]}], ["unsigned int", 2])
SIG["_ZN5Print7printlnEv"] = ([], ["unsigned int", 2])
SIG["_Z4tonehjm"] = ([U8("_pin"), {"n": "frequency", "t": "unsigned int", "w": 2, "r": [0]}, {"n": "duration", "t": "long unsigned int", "w": 4, "r": [0]}], ["void", 0])
SIG["attachInterrupt"] = ([U8("interruptNum"), {"n": "userFunc", "t": "fn*", "w": 2, "r": [0]}, {"n": "mode", "t": "int", "w": 2, "r": [0]}], ["void", 0])
SIG["strlen"] = ([], ["unsigned int", 2])
SIG["memcpy"] = ([], ["char*", 2])


def snapshot(B):
    out = {}
    for a, b in B.items():
        c = out[a] = Block(a)
        c.stmts = [S(s.kind, s.addr, s.res, s.a, s.space, s.info) for s in b.stmts]
        for s, t in zip(b.stmts, c.stmts):
            t.dev = s.dev
        c.term, c.succ, c.pred = b.term, list(b.succ), list(b.pred)
        c.phis = {g: dict(v) for g, v in b.phis.items()}
        c.insns = b.insns
    return out


def call(name, addr, args, res=None, like=None):
    s = S("call", addr, res, args, None, "api:" + name)
    s.dev = like
    return s


NOTES = {round(440 * 2 ** ((k - 57) / 12)) for k in range(108)}


def timer2(f):
    """What tone() puts into OCR2A and the clock bits of TCCR2B for a frequency."""
    for div, bits in ((1, 1), (8, 2), (32, 3), (64, 4), (128, 5), (256, 6)):
        ocr = 16000000 // f // 2 // div - 1
        if ocr <= 255:
            return ocr, bits
    return 16000000 // f // 2 // 1024 - 1 & 255, 7


class Text:
    """A statement written as a call with one number."""

    def __init__(self, name, s):
        self.name, self.s = name, s

    def __call__(self, fn):
        return f"{self.name}({fn.exact(self.s.a[0], 'U').t});"


class Rules:
    def __init__(self, G, lf, numbers=True):
        self.G, self.l, self.B, self.numbers = G, lf, lf.blocks, numbers

    def run(self):
        self.placed = set()          # empty blocks put in front of loops
        self.merge()
        self.same_phis()
        self.merge()
        for b in self.B.values():
            self.whole_millis(b)
            self.join_loads(b, 4)
            self.join_loads(b, 2)
            self.join_stores(b)
        self.promote()
        self.idioms()
        if self.promote():      # copies of arrays are known now, so more is certain about the stack
            self.idioms()
        self.tones = 0
        while self.tone():
            self.tones += 1
            self.G.toned = True
        for b in self.B.values():
            self.join_stores(b)
            self.join_run(b)
        self.isr_frame()
        self.index_loops()
        dr = {s.res for b in self.B.values() for s in b.stmts if s.kind == "call" and s.info == "api:digitalRead"}
        one = {mk("b2i", w, cmp("ne", r, const(0, 2))): byte(r, 0) if w == 1 else r for r in dr if r is not None for w in (1, 2)}
        self.replace(lambda x: one.get(x))
        self.merge()
        self.name_values()
        self.count_up()

    def idioms(self):
        for _ in range(60):
            ch = False
            for a in list(self.l.rpo):
                if a not in self.B:
                    continue
                b = self.B[a]
                while self.critical(b) or self.attach(b) or self.serial_begin(b) or self.digital_read(b) or self.newline(b) or self.analog_write(b):
                    ch = True
                if a in self.B and (self.analog_read(b) or self.delay(b) or self.select(b) or self.print_signed(b)
                                      or self.numbers and self.digits(b) or self.strlen(b) or self.wait(b) or self.copy_loop(b) or self.pin_mode(b) or self.shift_loop(b) or self.pulse_in(b) or self.print_str(b) or self.print_number(b)
                                      or self.print_choice(b) or self.short_wait(b) or self.print_float(b) or self.digital_write(b)):
                    ch = True
                    self.merge()
                    break
            if not ch:
                break
        self.merge()

    # -- plumbing ----------------------------------------------------------------------------------------------------
    def replace(self, f):
        """Rewrite every expression in the function."""
        memo = {}
        for b in self.B.values():
            for s in b.stmts:
                s.a = [subst(x, f, memo) if isinstance(x, E) else x for x in s.a]
            if b.term[0] in ("br", "sw"):
                b.term = (b.term[0], subst(b.term[1], f, memo), *b.term[2:])
            for g, v in b.phis.items():
                for p in v:
                    v[p] = subst(v[p], f, memo)
        for o in self.l.out.values():
            o["r"] = [subst(x, f, memo) for x in o["r"]]

    def uses(self, node):
        """Every place an expression containing node appears."""
        n = 0
        for b in self.B.values():
            xs = [x for s in b.stmts for x in s.a if isinstance(x, E)]
            if b.term[0] in ("br", "sw"):
                xs.append(b.term[1])
            if b.term[0] == "ret" and self.l.f.rets:
                xs += [self.l.out[b.a]["r"][r] for r in self.l.f.rets]
            for v in b.phis.values():
                xs += v.values()
            n += sum(1 for x in xs if node in x.deps or x is node)
        return n

    def merge(self):
        """Settle constant branches, drop unreachable blocks and join straight-line ones."""
        B = self.B
        while True:
            ch = False
            for b in B.values():
                if b.term[0] == "br" and (is_c(b.term[1]) or b.term[2] == b.term[3]):
                    keep = b.term[2] if not is_c(b.term[1]) or b.term[1].args[0] else b.term[3]
                    b.term = ("jmp", keep)
                    ch = True
            seen, todo = set(), [self.l.f.entry]
            while todo:
                a = todo.pop()
                if a not in seen:
                    seen.add(a)
                    todo += succs(B[a].term)
            for a in [a for a in B if a not in seen]:
                del B[a]
            for b in B.values():
                b.pred = []
            for a, b in B.items():
                b.succ = list(dict.fromkeys(succs(b.term)))
                for s in b.succ:
                    B[s].pred.append(a)
            for a, b in B.items():
                for g, v in b.phis.items():
                    for p in [p for p in v if p not in b.pred]:
                        del v[p]
            sub = {}
            for a, b in B.items():
                for g, v in list(b.phis.items()):
                    me = raw("phi", len(g), a, g)
                    vs = {x for x in v.values()} - {me}
                    if len(vs) == 1 and (len(b.pred) == 1 or is_c(next(iter(vs)))):
                        sub[me] = next(iter(vs))
                        del b.phis[g]
                    else:       # two copies of the same merge
                        for g2, v2 in b.phis.items():
                            if g2 is not g and len(g2) == len(g) and v2 == v:
                                sub[me] = raw("phi", len(g), a, g2)
                                del b.phis[g]
                                break
                            other = raw("phi", len(g2), a, g2)
                            if g2 is not g and len(g2) == len(g) and me not in sub and other not in sub and all(
                                    subst(x, lambda e: other if e is me else None) is v2[p] for p, x in v.items()):
                                sub[me] = other     # two counters in step
                                del b.phis[g]
                                break
            if sub:
                def f(x):
                    y = sub.get(x)
                    return subst(y, f) if y is not None else None
                self.replace(f)
                continue
            for a, b in list(B.items()):
                if b.term[0] == "jmp" and not b.stmts and not b.phis and a != self.l.f.entry and b.term[1] != a:
                    s = b.term[1]       # an empty stop on the way: go straight there
                    if any(p in B[s].pred for p in b.pred) and B[s].phis:
                        continue
                    for p in b.pred:
                        t = B[p].term
                        if t[0] == "jmp":
                            B[p].term = ("jmp", s)
                        elif t[0] == "br":
                            B[p].term = ("br", t[1], *[s if x == a else x for x in t[2:]])
                        else:
                            break
                    else:
                        for v in B[s].phis.values():
                            x = v.pop(a)
                            for p in b.pred:
                                v[p] = x
                        ch = True
                        break
            if ch:
                continue
            for a, b in list(B.items()):
                if b.term[0] == "jmp":
                    s = b.term[1]
                    if s != a and B[s].pred == [a] and s != self.l.f.entry:
                        t = B[s]
                        b.stmts += t.stmts
                        b.term = t.term
                        self.l.out[a] = self.l.out[s]
                        for q in succs(t.term):
                            for v in B[q].phis.values():
                                if s in v:
                                    v[a] = v.pop(s)
                        del B[s]
                        ch = True
                        break
            if not ch:
                break
        self.l.order()

    def join_loads(self, b, n):
        """Bytes read from neighbouring places and also stored, or used together, side by side are one number."""
        st, i = b.stmts, 0
        while i + n <= len(st):
            q = st[i:i + n]
            i += 1
            if not all(s.kind == "load" and s.space == q[0].space and s.space in ("ram", "flash") and s.res.w == 1 for s in q):
                continue
            if n == 2 and mk("add", 2, q[1].a[0], const(1, 2)) is q[0].a[0]:
                q = q[::-1]
            if not all(mk("add", 2, q[0].a[0], const(k, 2)) is s.a[0] for k, s in enumerate(q)):
                continue
            to = {}
            for x in st[i + n - 1:i + n + 10]:
                if x.kind == "store" and x.space == "ram":
                    to[x.a[1]] = x.a[0]
            A = to.get(q[0].res)
            copied = A is not None and all(to.get(s.res) is mk("add", 2, A, const(k, 2)) for k, s in enumerate(q))
            if not (self.wide_elsewhere(q[0].a[0], n) or copied or self.ored([s.res for s in q])):
                continue
            r = raw("res", n, ("pair", q[0].addr))
            sub = {s.res: byte(r, k) for k, s in enumerate(q)}
            st[i - 1:i + n - 1] = [S("load", q[0].addr, r, [q[0].a[0]], q[0].space)]
            self.replace(lambda x: sub.get(x))

    def ored(self, rs):
        """Are these bytes tested for zero as a group?"""
        def parts(x):
            return parts(x.args[0]) + parts(x.args[1]) if x.op == "or" else [x]
        for b in self.B.values():
            for x in ([b.term[1]] if b.term[0] == "br" else []) + [x for s in b.stmts for x in s.a if isinstance(x, E)]:
                if rs[0] in x.deps:
                    for y in walk(x):
                        if y.op in ("eq", "ne") and is_c(y.args[1], 0) and y.args[0].op == "or":
                            z = parts(y.args[0])
                            if len(z) == len(rs) and set(z) == set(rs):
                                return True
        return False

    def same_phis(self):
        """A merge that only ever brings together one value is that value, even around loops."""
        val, top = {}, object()
        phis = {}
        for a in self.l.rpo:
            if a in self.B:
                for g, v in self.B[a].phis.items():
                    phis[raw("phi", len(g), a, g)] = v
        val = {p: top for p in phis}
        ch = True
        while ch:
            ch = False
            for p, v in phis.items():
                xs = {val.get(x, x) for x in v.values()} - {top}
                n = top if not xs else next(iter(xs)) if len(xs) == 1 else p
                if val[p] is p:
                    continue
                if n is not val[p]:
                    val[p] = n if val[p] is top else p
                    ch = True
        sub = {p: v for p, v in val.items() if v is not p and v is not top}
        if not sub:
            return
        for p in sub:
            del self.B[p.args[0]].phis[p.args[1]]
        self.replace(lambda x: sub.get(x))

    def join_run(self, b):
        """Four bytes of one number stored in any mix of pieces."""
        i = 0
        while i < len(b.stmts):
            j, n = i, 0
            while j < len(b.stmts) and b.stmts[j].kind == "store" and b.stmts[j].space == "ram" and n < 4:
                n += b.stmts[j].a[1].w
                j += 1
            q = b.stmts[i:j]
            if n == 4 and len(q) > 1:
                for r in (q, q[::-1]):
                    off = 0
                    for s in r:
                        if s.a[0] is not mk("add", 2, r[0].a[0], const(off, 2)):
                            break
                        off += s.a[1].w
                    else:
                        v = cat([s.a[1] for s in r])
                        if v.op != "cat" and not is_c(v):
                            b.stmts[i:j] = [S("store", q[0].addr, None, [r[0].a[0], v], "ram")]
                            break
            i += 1

    def copy_loop(self, b):
        """n = 8; do { *d++ = *s++; } while (--n);   ->   memcpy(d, s, 8)"""
        k = self.self_loop(b)
        if not k:
            return False
        h, x, c, b = k
        st = h.stmts
        if len(st) != 2 or st[0].kind != "load" or st[0].space != "ram" or st[1].kind != "store" or st[1].space != "ram" or st[1].a[1] is not st[0].res or st[0].res.w != 1:
            return False
        ph = {raw("phi", len(g), h.a, g): v for g, v in h.phis.items()}
        src, dst = st[0].a[0], st[1].a[0]
        cnt = [p for p, v in ph.items() if p is not src and p is not dst]
        if src not in ph or dst not in ph or len(cnt) != 1 or any(ph[p][h.a] is not mk("add", 2, p, const(1, 2)) for p in (src, dst)):
            return False
        n = cnt[0]
        if ph[n][h.a] is not mk("add", n.w, n, const(-1, n.w)) or c is not cmp("ne", n, const(1, n.w)) or not is_c(ph[n][b.a]) or not ph[n][b.a].args[0]:
            return False
        N = ph[n][b.a].args[0]
        gone = set(ph) | {st[0].res}
        ends = {p: mk("add", 2, ph[p][b.a], const(N - 1, 2)) for p in (src, dst)}
        if any((gone - {src, dst}) & e.deps for a, q in self.B.items() if a != h.a for e in self.of(q)):
            return False
        b.stmts.append(call("memcpy", st[0].addr, [ph[dst][b.a], ph[src][b.a], const(N, 2)]))
        self.leave(b, h, x)
        self.replace(lambda e: ends.get(e))
        return True

    def join_stores(self, b):
        """Two single-byte stores of one 16-bit value are one store."""
        for _ in range(3):
            i = 0
            while i + 1 < len(b.stmts):
                s, t = b.stmts[i], b.stmts[i + 1]
                j = i + 1
                # loads of other places may sit between the halves
                while j + 1 < len(b.stmts) and b.stmts[j].kind == "load" and b.stmts[j].space in ("ram", "flash") and s.kind == "store" and is_c(s.a[0]) and is_c(b.stmts[j].a[0]) \
                        and abs(b.stmts[j].a[0].args[0] - s.a[0].args[0]) > 4:
                    j += 1
                t = b.stmts[j]
                if s.kind == t.kind == "store" and s.space == t.space:
                    m = self.pair(s, t) or self.pair(t, s)
                    if m:
                        b.stmts[i] = S("store", s.addr, None, m, s.space)
                        del b.stmts[j]
                        continue
                i += 1

    def pair(self, lo, hi):
        w = lo.a[1].w
        if hi.a[1].w != w or w > 2 or mk("add", 2, lo.a[0], const(w, 2)) is not hi.a[0]:
            return None
        if lo.space == "io" and not (is_c(lo.a[0]) and lo.a[0].args[0] in (0x84, 0x86, 0x88, 0x8A)):
            return None
        x, y = lo.a[1], hi.a[1]
        v = cat([x, y])
        if is_c(v) and lo.space == "ram" and not is_c(lo.a[0]) and w == 1:
            return [lo.a[0], v]
        if v.op == "cat" or is_c(v):
            if not (is_c(v) and lo.space == "ram" and self.wide_elsewhere(lo.a[0], 2 * w)) and not (is_c(v) and lo.space == "io"):
                return None
        if v.op == "zext" and not (lo.space == "io" or self.wide_elsewhere(lo.a[0], 2 * w)):
            return None
        return [lo.a[0], v]

    def wide_elsewhere(self, a, w):
        if not is_c(a):
            return False
        if not hasattr(self.G, "wideuse"):
            u = self.G.wideuse = set()
            for lf in self.G.l.values():
                for b in lf.blocks.values():
                    for s in b.stmts:
                        if s.kind == "load" and is_c(s.a[0]) and s.res.w > 1:
                            u.add((s.a[0].args[0], s.res.w))
        return (a.args[0], w) in self.G.wideuse

    # -- port registers ------------------------------------------------------------------------------------------------
    def rmw(self, st, i):
        """st[i], st[i+1] = load R; store R (old | mask) or (old & ~mask), one bit. -> (register, bit, set?)"""
        if i + 1 >= len(st):
            return None
        a, b = st[i], st[i + 1]
        if a.kind != "load" or b.kind != "store" or a.space != "io" or b.space != "io" or a.a[0] is not b.a[0] or not is_c(a.a[0]):
            return None
        v = b.a[1]
        if v.op in ("or", "and") and v.args[0] is a.res and is_c(v.args[1]):
            k = v.args[1].args[0]
            k = k if v.op == "or" else ~k & 255
            if k and k & k - 1 == 0 and self.uses(a.res) == 1:
                return a.a[0].args[0], k.bit_length() - 1, v.op == "or"
        return None

    def pwm_off(self, st, i, pin):
        """Does the pair just before st[i] switch off PWM on this pin?"""
        if i < 2 or pin not in PWM:
            return False
        r = self.rmw(st, i - 2)
        return r == (PWM[pin][0], PWM[pin][1], False)

    def critical(self, b):
        """old = SREG; cli(); ...; SREG = old   around something short."""
        st = b.stmts
        for i, s in enumerate(st):
            if s.kind != "load" or not is_c(s.a[0], SREG) or i + 1 >= len(st) or st[i + 1].kind != "cli":
                continue
            j = next((j for j in range(i + 2, min(i + 12, len(st))) if st[j].kind == "store" and is_c(st[j].a[0], SREG)), None)
            if j is None or st[j].a[1] is not s.res or self.uses(s.res) != 1:
                continue
            body = st[i + 2:j]
            pre = i
            new = None
            if not body:
                new = []
            elif len(body) == 1 and body[0].kind == "load" and body[0].space == "ram" and is_c(body[0].a[0], self.G.syms.get("timer0_millis", -1)) and body[0].res.w == 4:
                new = [call("millis", s.addr, [], body[0].res)]
            elif len(body) == 2 and self.rmw(body, 0):
                reg, bit, on = self.rmw(body, 0)
                p = pin_of(reg, bit)
                if p and p[0] == "ddr" and on:
                    new = [call("pinMode", s.addr, [const(p[1], 1), const(1, 1)])]
                elif p and p[0] == "port":
                    if p[1] in PWM:
                        if not self.pwm_off(st, i, p[1]):
                            continue
                        pre = i - 2
                    new = [call("digitalWrite", s.addr, [const(p[1], 1), const(int(on), 1)])]
            elif len(body) == 4 and self.rmw(body, 0) and self.rmw(body, 2):
                x, y = self.rmw(body, 0), self.rmw(body, 2)
                p, q = pin_of(*x[:2]), pin_of(*y[:2])
                if p and q and p[0] == "ddr" and q[0] == "port" and p[1] == q[1] and not x[2]:
                    new = [call("pinMode", s.addr, [const(p[1], 1), const(2 if y[2] else 0, 1)])]
            if new is None:
                continue
            b.stmts = st[:pre] + new + st[j + 1:]
            return True
        return False

    def attach(self, b):
        """intFunc[n] = f; EICRA = ...mode; EIMSK |= 1 << n   ->   attachInterrupt(n, f, mode)"""
        hooks = self.G.p.hooks
        for i, s in enumerate(b.stmts):
            if s.kind != "store" or s.space != "ram" or not is_c(s.a[0]) or s.a[0].args[0] not in hooks or not is_c(s.a[1]) or i + 4 >= len(b.stmts):
                continue
            n = int(self.G.p.funcs[hooks[s.a[0].args[0]]].isr == "INT1")
            l, w, l2, w2 = b.stmts[i + 1:i + 5]
            if [x.kind for x in (l, w, l2, w2)] != ["load", "store"] * 2 or [x.a[0] for x in (l, w, l2, w2)] != [const(0x69, 2)] * 2 + [const(0x3D, 2)] * 2:
                continue
            keep = mk("and", 1, l.res, const(~(3 << 2 * n) & 255, 1))
            mode = next((m for m in range(4) if w.a[1] is (mk("or", 1, keep, const(m << 2 * n, 1)) if m else keep)), None)
            if mode is None or w2.a[1] is not mk("or", 1, l2.res, const(1 << n, 1)) or self.uses(l.res) != 1 or self.uses(l2.res) != 1:
                continue
            b.stmts[i:i + 5] = [call("attachInterrupt", s.addr, [const(n, 1), s.a[1], const(mode, 2)])]
            return True
        return False

    # -- tone() ---------------------------------------------------------------------------------------------------------------
    TIMERS = {0x44, 0x45, 0x47, 0x6E, 0x6F, 0x70, 0x80, 0x81, 0x88, 0x89, 0xB0, 0xB1, 0xB3}

    def promote(self):
        """Values the compiler parked on the stack because it ran out of registers were ordinary variables."""
        S16 = lambda k: k - 0x10000 if k >= 0x8000 else k
        frame = lambda a: S16(split_addr(a)[0] or 0) if (t := split_addr(a)[1]) and len(t) == 1 and t[0].op == "sp" else None
        acc, taken, sized = {}, set(), {}
        for b in self.B.values():
            for s in b.stmts:
                xs = [x for x in s.a if isinstance(x, E)]
                if s.kind in ("load", "store") and s.space == "ram" and frame(s.a[0]) is not None:
                    k, w = frame(s.a[0]), s.res.w if s.kind == "load" else s.a[1].w
                    acc.setdefault((k, w), set()).add(s.kind)
                    xs = xs[1:]
                elif self.name_of(s) == "memcpy" and len(s.a) == 3 and is_c(s.a[2]):
                    for x in s.a[:2]:
                        if frame(x) is not None:
                            sized[frame(x)] = max(sized.get(frame(x), 0), s.a[2].args[0])
                taken |= {k for x in xs for k in self.frame_uses(x)}
            if b.term[0] in ("br", "sw"):
                taken |= set(self.frame_uses(b.term[1]))
            taken |= {k for v in b.phis.values() for x in v.values() for k in self.frame_uses(x)}
        # slots that overlap are one variable
        groups = []
        for k, w in sorted(acc):
            if groups and k < groups[-1][1]:
                groups[-1][1] = max(groups[-1][1], k + w)
                groups[-1][2].append((k, w))
            else:
                groups.append([k, k + w, [(k, w)]])
        n = 0
        taken = {k for k in taken if k in sized or not any(b < k <= b + z for b, z in sized.items())}       # inside an array, or its end
        for lo_, hi, ms in groups:
            w = hi - lo_
            if w not in (1, 2, 4) or {q for m in ms for q in acc[m]} != {"load", "store"}:
                continue
            if any(k < hi and (k not in sized or k + sized[k] > lo_) for k in taken):       # may belong to an array that is reached by address
                continue
            self.slot(lo_, w, frame)
            n += 1
        self.merge()
        return n

    def frame_uses(self, x):
        """Frame addresses an expression makes, as offsets."""
        out, todo = [], [x]
        while todo:
            e = todo.pop()
            if e.op == "sp":
                out.append(0)
            elif e.op == "add":
                c, ts = split_addr(e)
                if any(t.op == "sp" for t in ts):
                    out.append((c or 0) - 0x10000 if (c or 0) >= 0x8000 else c or 0)
                todo += [t for t in ts if t.op != "sp"]
            else:
                todo += [y for y in e.args if isinstance(y, E)]
        return out

    def slot(self, k0, w, frame):
        """Turn one stack slot into a value that is passed along between blocks."""
        g = tuple(("slot", k0, i) for i in range(w))
        mine = lambda s: s.kind in ("load", "store") and s.space == "ram" and frame(s.a[0]) is not None and k0 <= frame(s.a[0]) < k0 + w
        heads = {a for a, b in self.B.items() if len(b.pred) != 1}
        end, sub, todo = {}, {}, list(self.l.rpo)
        for a in todo:
            b = self.B[a]
            v = raw("phi", w, a, g) if a in heads and b.pred else const(0, w) if a in heads else end[b.pred[0]]
            out = []
            for s in b.stmts:
                if not mine(s):
                    out.append(s)
                    continue
                k, n = frame(s.a[0]) - k0, s.res.w if s.kind == "load" else s.a[1].w
                bs = [byte(v, i) for i in range(w)]
                if s.kind == "load":
                    sub[s.res] = v if n == w else cat(bs[k:k + n])
                else:
                    x = s.a[1]
                    if any(y.op in ("mul", "sdiv", "udiv", "smod", "umod", "fmul", "fdiv", "fadd", "fsub") for y in walk(x)):     # worth keeping
                        r = next((q.res for q in b.stmts if q.kind == "let" and q.a[0] is x and q in out), None)
                        if r is None:
                            r = raw("res", x.w, ("slot", s.addr, k0))
                            out.append(S("let", s.addr, r, [x]))
                        x = r
                    v = x if n == w else cat(bs[:k] + [byte(x, i) for i in range(n)] + bs[k + n:])
            b.stmts = out
            end[a] = v
        for a in heads:
            if self.B[a].pred:
                self.B[a].phis[g] = {p: end[p] for p in self.B[a].pred}
        def f(x):
            y = sub.get(x)
            return subst(y, f) if y is not None else None
        self.replace(f)
        # only keep the merges somebody needs
        me = {a: raw("phi", w, a, g) for a in heads if self.B[a].pred}
        need, todo = set(), []
        for b in self.B.values():
            xs = [x for s in b.stmts for x in s.a if isinstance(x, E)] + ([b.term[1]] if b.term[0] in ("br", "sw") else []) + [x for h, v in b.phis.items() if h != g for x in v.values()]
            todo += [a for a, p in me.items() if any(p is x or p in x.deps for x in xs)]
        while todo:
            a = todo.pop()
            if a not in need:
                need.add(a)
                todo += [c for c, p in me.items() if any(p is x or p in x.deps for x in self.B[a].phis[g].values())]
        for a in me:
            if a not in need:
                del self.B[a].phis[g]
        # a merge of one value with itself is that value
        while True:
            for a in need:
                ph = self.B[a].phis.get(g)
                vs = {x for x in ph.values()} - {me[a]} if ph else ()
                if ph and len(vs) == 1:
                    y = next(iter(vs))
                    del self.B[a].phis[g]
                    self.replace(lambda x: y if x is me[a] else None)
                    break
            else:
                break

    def tone(self):
        """tone() is long, and a sketch that calls it once gets all of it copied in. Find where it starts (it looks up its
        own list of pins), take in everything that only prepares timers, and see what it was asked to play."""
        sy = self.G.p.syms
        pins, count = sy.get(("D", "_ZL9tone_pins")), sy.get(("D", "timer2_toggle_count"))
        if not pins or not count:
            return False
        own = {pins} | {sy[k] for k in (("D", "timer2_pin_port"), ("D", "timer2_pin_mask")) if k in sy} | {count + d for d in (0, -13, -9, 13, 9)}
        looks = lambda s: s.kind == "load" and s.space == "ram" and split_addr(s.a[0])[0] == pins
        spill = lambda a: a.op == "add" and a.args[0].op == "sp" and is_c(a.args[1])
        dev = lambda s: is_c(s.a[0]) and (s.space == "io" and s.a[0].args[0] in self.TIMERS or s.space == "ram" and (s.a[0].args[0] in own or count - 14 <= s.a[0].args[0] < count + 14))

        def fits(s):
            if s.kind == "load":
                return True
            if s.kind == "store":
                return dev(s) or s.space == "ram" and (spill(s.a[0]) or split_addr(s.a[0])[0] == pins)
            return s.kind == "let" or s.kind == "call" and self.name_of(s) == "pinMode"
        for a in list(self.l.rpo):
            if a not in self.B:
                continue
            A = self.B[a]
            i = next((i for i, s in enumerate(A.stmts) if looks(s)), None)
            if i is None or not all(fits(s) for s in A.stmts[i:]):
                continue
            R, ends = {a}, None
            for _ in range(200):
                out = {q for r in R for q in succs(self.B[r].term)} - R
                started = any(s.kind == "store" and s.space == "io" and is_c(s.a[0], 0xB3) for r in R for s in (self.B[r].stmts if r != a else A.stmts[i:]))
                if len(out) == 1 and started:
                    ends = next(iter(out))
                    break
                nx = [q for q in out if set(self.B[q].pred) <= R and all(fits(s) for s in self.B[q].stmts) and self.B[q].term[0] in ("jmp", "br")]
                if not nx:
                    break
                R.add(min(nx, key=lambda q: self.l.rpo.index(q) if q in self.l.rpo else 0))
            if ends is None:
                continue
            body = A.stmts[i:] + [s for r in R if r != a for s in self.B[r].stmts]
            more = [self.B[q].term[1] for q in R if self.B[q].term[0] == "br"] + [x for q in R if q != a for v in self.B[q].phis.values() for x in v.values()]
            more += [x for v in self.B[ends].phis.values() for x in v.values()]
            asked = self.asked(body, count, more)
            if asked:           # a value put aside on the stack and fetched again
                put = {}
                for s in body:
                    if s.kind == "store" and spill(s.a[0]):
                        put[s.a[0]] = None if s.a[0] in put else s.a[1]
                back = {}
                for s in body:
                    if s.kind == "load" and s.space == "ram" and spill(s.a[0]):
                        v = put.get(s.a[0])
                        if v is not None and v.w >= s.res.w:
                            back[s.res] = v if v.w == s.res.w else lo(v, s.res.w)
                asked = [subst(subst(x, back.get, {}), back.get, {}) for x in asked]
            X = self.B[ends]
            vals = [{v[p] for p in v if p in R} for v in X.phis.values()]
            slots = {s.a[0] for s in body if s.kind == "store" and spill(s.a[0])}
            if not asked or any(len(v) != 1 for v in vals) or any(s.kind == "load" and s.a[0] in slots for q, b in self.B.items() if q not in R for s in b.stmts):
                continue
            keep, out = snapshot(self.B), {k: {**o, "r": list(o["r"])} for k, o in self.l.out.items()}
            need = {d for x in asked for d in (x, *x.deps)}
            loads = [s for s in body if s.kind == "load" and s.space == "ram" and s.res in need and spill(s.a[0]) and s.a[0] not in slots]
            A.stmts = A.stmts[:i] + loads + [call("_Z4tonehjm", A.stmts[i].addr, asked)]
            for v in X.phis.values():
                x = next(v[p] for p in v if p in R)
                for p in R:
                    v.pop(p, None)
                v[a] = x
            A.term = ("jmp", ends)
            self.merge()
            from .sketch import undefined
            if undefined(self.l):
                self.B.clear()
                self.B.update(keep)
                self.l.out = out
                self.l.order()
                continue
            return True
        return False

    def asked(self, body, count, more):
        """Pin, frequency and duration, from what the inlined tone() computes."""
        pin = next((s.a[0] for s in body if s.kind == "call"), None)
        n = next((s.a[1] for s in body if s.kind == "store" and is_c(s.a[0], count) and s.a[1].w == 4), None)
        if n is None:       # stored byte by byte
            bs = [next((s.a[1] for s in body if s.kind == "store" and is_c(s.a[0], count + k) and s.a[1].w == 1), None) for k in range(4)]
            n = cat(bs) if None not in bs else None
        if pin is None or n is None:
            return None
        zero, f = const(0, 4), None
        for e in [e for s in body for e in s.a if isinstance(e, E)] + more:
            for x in walk(e):
                if x.op in ("sdiv", "udiv") and is_c(x.args[0]) and x.args[0].args[0] in (8000000, 1000000, 250000, 125000, 62500, 31250):
                    f = x.args[1]
        if f is not None:
            f = f.args[0] if f.op == "zext" and f.args[0].w == 2 else lo(f, 2)
            if is_c(n, 0xFFFFFFFF):
                return [pin, f, zero]
            if n.op == "udiv" and is_c(n.args[1], 1000) and n.args[0].op == "mul":
                twice = mk("zext", 4, mk("shl", 2, f, const(1, 1)))
                x, y = n.args[0].args
                return [pin, f, x if y is twice else y]
            return None
        # a fixed note: only the timer settings are left, so pick the roundest frequency that gives exactly those
        ocr = next((s.a[1].args[0] for s in body if s.kind == "store" and is_c(s.a[0], 0xB3) and is_c(s.a[1])), None)
        pre = next((s.a[1].args[1].args[0] for s in body[::-1] if s.kind == "store" and is_c(s.a[0], 0xB1) and s.a[1].op == "or" and is_c(s.a[1].args[1])), None)
        if ocr is None or pre is None:
            return None
        fits = [q for q in range(31, 65536) if timer2(q) == (ocr, pre)]
        if not fits:
            return None
        known = [q for q in fits if q in NOTES]
        q = known[0] if known else next(q for k in (1000, 500, 100, 50, 10, 5, 1) for q in fits if q % k == 0)
        if is_c(n, 0xFFFFFFFF):
            return [pin, const(q, 2), zero]
        if n.op == "udiv" and is_c(n.args[1], 1000) and n.args[0].op == "mul" and is_c(n.args[0].args[1]) and n.args[0].args[1].args[0] in [2 * q for q in fits]:
            return [pin, const(n.args[0].args[1].args[0] // 2, 2), n.args[0].args[0]]
        if not is_c(n):
            return None
        for q in (known or [q]) + fits:
            ds = [d for d in range(n.args[0] * 500 // q, (n.args[0] + 1) * 500 // q + 2) if d and 2 * q * d // 1000 == n.args[0]]
            if ds:
                return [pin, const(q, 2), const(next(d for k in (1000, 500, 100, 50, 10, 5, 1) for d in ds if d % k == 0), 4)]
        return None

    def digital_write(self, b):
        """old = SREG; cli(); PORT = v ? PORT | bit : PORT & ~bit; SREG = old   ->   digitalWrite(pin, v)"""
        st = b.stmts
        if b.term[0] != "br" or len(st) < 2 or st[-1].kind != "cli" or st[-2].kind != "load" or not is_c(st[-2].a[0], SREG):
            return False
        sreg, bit, on = st[-2].res, None, {}
        X, Y = (self.B[q] for q in b.term[2:])
        if X is Y or X.term[0] != "jmp" or Y.term != X.term:
            return False
        J = self.B[X.term[1]]
        if sorted(J.pred) != sorted([X.a, Y.a]) or len(J.phis) != 1 or len(J.stmts) < 2:
            return False
        w, z = J.stmts[:2]
        g, vs = next(iter(J.phis.items()))
        me = raw("phi", len(g), J.a, g)
        if w.kind != "store" or w.space != "io" or not is_c(w.a[0]) or w.a[1] is not me or self.uses(me) != 1 or z.kind != "store" or not is_c(z.a[0], SREG) or z.a[1] is not sreg or self.uses(sreg) != 1:
            return False
        for q in (X, Y):
            v = vs[q.a]
            if q.pred != [b.a] or q.phis or len(q.stmts) != 1 or q.stmts[0].kind != "load" or q.stmts[0].a[0] is not w.a[0]:
                return False
            if v.op not in ("and", "or") or v.args[0] is not q.stmts[0].res or not is_c(v.args[1]):
                return False
            k = v.args[1].args[0] if v.op == "or" else ~v.args[1].args[0] & 255
            if not k or k & k - 1 or bit not in (None, k):
                return False
            bit, on[q.a] = k, v.op == "or"
        p = pin_of(w.a[0].args[0], bit.bit_length() - 1)
        if not p or p[0] != "port" or on[X.a] == on[Y.a]:
            return False
        pre = len(st) - 2
        if p[1] in PWM:
            if not self.pwm_off(st, pre, p[1]):
                return False
            pre -= 2
        c = b.term[1] if on[X.a] else mk("not", 0, b.term[1])
        b.stmts = st[:pre] + [call("digitalWrite", w.addr, [const(p[1], 1), mk("b2i", 1, c)])]
        J.stmts, J.phis = J.stmts[2:], {}
        b.term = ("jmp", J.a)
        return True

    def analog_write(self, b):
        """pinMode(pin, OUTPUT); if (v == 0) digitalWrite(pin, LOW); else if (v == 255) digitalWrite(pin, HIGH); else start PWM   ->   analogWrite(pin, v)"""
        def full(s, name):
            """Both arguments, also when the compiler made a copy of the function with one of them built in."""
            if self.name_of(s) == name:
                it = iter(s.a)
                ps = self.G.summ[s.info].lib.params
                v = [next(it, None) if "r" in p else const(p["c"], p["w"]) if "c" in p else None for p in ps]
                v = [x for _, x in sorted(zip(ps, v), key=lambda q: q[0]["n"] != "pin")]
                if len(v) == 2 and None not in v:
                    return v

        def out(s):
            v = full(s, "pinMode")
            return v[0].args[0] if v and is_c(v[0]) and is_c(v[1], 1) else None

        def starts(st, pin):
            """The two steps that start PWM; returns the level."""
            reg, bit, ocr, w = PWM[pin]
            if len(st) >= 3 and self.rmw(st, 0) == (reg, bit, True) and st[2].kind == "store" and st[2].space == "io" and is_c(st[2].a[0], ocr) and st[2].a[1].w == w:
                return st[2].a[1]

        def writes(s, pin):
            v = full(s, "digitalWrite")
            return v[1] if v and is_c(v[0], pin) else None
        for i, s in enumerate(b.stmts):         # a fixed level: only the last branch is left
            pin = out(s)
            v = starts(b.stmts[i + 1:i + 4], pin) if pin in PWM else None
            if v is not None and is_c(v) and v.args[0] not in (0, 255):
                b.stmts[i:i + 4] = [call("analogWrite", s.addr, [const(pin, 1), const(v.args[0], 2)])]
                return True
        if b.term[0] != "br" or not b.stmts or out(b.stmts[-1]) not in PWM:
            return False
        pin = out(b.stmts[-1])

        def test(q, n):
            """Block q goes to the first place if x is n, else to the second."""
            t = self.B[q].term
            if t[0] == "br":
                c = t[1]
                neg = c.op == "not"
                c = c.args[0] if neg else c
                if c.op in ("eq", "ne") and is_c(c.args[1], n):
                    return (c.args[0], *(t[2:] if (c.op == "eq") != neg else t[:1:-1]))
        z = test(b.a, 0)
        if not z or z[2] not in self.B or self.B[z[2]].pred != [b.a] or self.B[z[2]].stmts or self.B[z[2]].phis:
            return False
        x, low, C = z
        f = test(C, 255)
        if not f or f[0] is not x or self.B[f[2]].pred != [C]:
            return False
        P = self.B[f[2]]
        v = starts(P.stmts, pin)
        if v is None or P.phis or len(P.stmts) != 3 or P.term[0] != "jmp":
            return False
        same = v is x or v.w < x.w and v is lo(x, v.w) or v.w > x.w and v is mk("zext", v.w, x)
        J, ends = self.B[P.term[1]], {P.a}
        gone = {C, P.a}
        for q, frm, lvl in ((low, b.a, 0), (f[1], C, 1)):
            D = self.B[q]
            if not D.stmts:
                return False
            w = writes(D.stmts[0], pin)
            if w is not None and w.op == "phi" and w.args[0] == D.a and len(D.phis) == 1:
                w = next(iter(D.phis.values())).get(frm)
            elif D.phis:
                return False
            if w is None or not is_c(w, lvl) or len(D.stmts) != 1 or D.term != ("jmp", J.a) or not set(D.pred) <= {b.a, C}:
                return False
            gone.add(D.a)
            ends.add(D.a)
        if not same or any(len({vs[e] for e in ends}) != 1 for vs in J.phis.values()):
            return False
        for vs in J.phis.values():
            y = vs[P.a]
            for e in ends:
                del vs[e]
            vs[b.a] = y
        b.stmts[-1] = call("analogWrite", b.stmts[-1].addr, [const(pin, 1), x if x.w == 2 else lo(x, 2) if x.w > 2 else mk("zext", 2, x)])
        b.term = ("jmp", J.a)
        self.merge()
        return True

    def table_read(self, s, name, scale_=0):
        """If s reads the core's table `name`, what is the entry number?"""
        a = self.G.p.syms.get(("F", name))
        if a is None or s.kind != "load" or s.space != "flash":
            return None
        c, ts = split_addr(s.a[0])
        if c != a or not ts:
            return None
        i = ts[0]
        for t in ts[1:]:
            i = mk("add", 2, i, t)
        if scale_:
            return i.args[0] if i.op == "shl" and is_c(i.args[1], 1) else None
        return i

    def pin_mode(self, b):
        """pinMode with a pin that is only known at run time."""
        if b.term[0] != "br" or len(b.stmts) < 2:
            return False
        st = b.stmts[-2:]
        for m, p in (st, st[::-1]):
            pin = self.table_read(m, "digital_pin_to_bit_mask_PGM")
            if pin is None or self.table_read(p, "digital_pin_to_port_PGM") is not pin or m.res.w != 1 or p.res.w != 1:
                continue
            for w, j, o in ((b.term[2], b.term[3], "ne"), (b.term[3], b.term[2], "eq")):
                W = self.B[w]
                if b.term[1] is not cmp(o, p.res, const(0, 1)) or W.pred != [b.a] or W.term != ("jmp", j) or self.B[j].phis:
                    continue
                q = list(W.stmts)
                regs = {}
                while q and q[0].kind == "load" and q[0].space == "flash":
                    for n in ("port_to_mode_PGM", "port_to_output_PGM"):
                        i = self.table_read(q[0], n, 1)
                        if i is mk("zext", 2, p.res):
                            regs[q[0].res] = n
                    q.pop(0)
                if len(q) < 5 or q[0].kind != "load" or not is_c(q[0].a[0], SREG) or q[1].kind != "cli" or q[-1].kind != "store" or not is_c(q[-1].a[0], SREG) or q[-1].a[1] is not q[0].res:
                    continue
                q, ops = q[2:-1], []
                while len(q) >= 2 and q[0].kind == "load" and q[1].kind == "store" and q[0].a[0] is q[1].a[0] and q[0].a[0] in regs:
                    v, old = q[1].a[1], q[0].res
                    on = v is mk("or", 1, old, m.res) or v is mk("or", 1, m.res, old)
                    off = any(v is mk("and", 1, *z) for z in ((old, mk("com", 1, m.res)), (mk("com", 1, m.res), old)))
                    ops.append((regs[q[0].a[0]], "on" if on else "off" if off else "?"))
                    q = q[2:]
                mode = {(("port_to_mode_PGM", "on"),): 1, (("port_to_mode_PGM", "off"), ("port_to_output_PGM", "off")): 0,
                        (("port_to_mode_PGM", "off"), ("port_to_output_PGM", "on")): 2}.get(tuple(ops))
                if q or mode is None or self.uses(m.res) > len(ops) + 0 and any(m.res in e.deps for c in self.B.values() if c is not W for e in self.of(c)):
                    continue
                if any(p.res in e.deps for c in self.B.values() if c is not W for s in c.stmts for e in s.a if isinstance(e, E)):
                    continue
                b.stmts[-2:] = [call("pinMode", m.addr, [byte(pin, 0), const(mode, 1)])]
                b.term = ("jmp", j)
                return True
        return False

    def digital_read(self, b):
        st = b.stmts
        for i, s in enumerate(st):
            if s.kind != "load" or s.space != "io" or not is_c(s.a[0]) or s.a[0].args[0] not in (0x23, 0x26, 0x29):
                continue
            ms = set()

            def look(x):
                if x is s.res:
                    ms.add(None)
                elif x.op == "and" and x.args[0] is s.res and is_c(x.args[1]):
                    ms.add(x.args[1].args[0])
                else:
                    for y in x.args:
                        if isinstance(y, E) and (s.res in y.deps):
                            look(y)
            for x in self.all_exprs():
                if s.res in x.deps:
                    look(x)
            if len(ms) != 1 or None in ms:
                continue
            m = ms.pop()
            if m & m - 1:
                continue
            p = pin_of(s.a[0].args[0], m.bit_length() - 1)
            if not p:
                continue
            pre = i
            if p[1] in PWM:
                if not self.pwm_off(st, i, p[1]):
                    continue
                pre = i - 2
            r2 = raw("res", 2, ("dr", s.addr))
            old = mk("and", 1, s.res, const(m, 1))
            # the bit is only ever tested against zero
            z = {cmp(o, old, const(0, 1)): cmp(o, r2, const(0, 2)) for o in ("eq", "ne")}
            bad = []

            on = cmp("ne", old, const(0, 1))

            def f(x):
                if x.op == "b2i" and x.args[0] is on and x.w:       # digitalRead gives exactly 0 or 1
                    return lo(r2, x.w) if x.w <= 2 else mk("zext", x.w, r2)
                if x in z:
                    return z[x]
                if x is old:
                    bad.append(x)
                return None
            memo = {}
            for x in self.all_exprs():
                subst(x, f, memo)
            if bad:
                continue
            self.replace(f)
            b.stmts = st[:pre] + [call("digitalRead", s.addr, [const(p[1], 1)], r2)] + st[i + 1:]
            return True
        return False

    def all_exprs(self):
        out = []
        for b in self.B.values():
            out += [x for s in b.stmts for x in s.a if isinstance(x, E)]
            if b.term[0] in ("br", "sw"):
                out.append(b.term[1])
            for v in b.phis.values():
                out += v.values()
            if b.term[0] == "ret":
                out += [self.l.out[b.a]["r"][r] for r in self.l.f.rets]
        return out

    # -- analogRead ----------------------------------------------------------------------------------------------------
    def analog_read(self, b):
        """ADMUX = ref | channel; start; wait for the busy bit; read the result."""
        st = b.stmts
        if len(st) < 3 or b.term[0] != "jmp":
            return False
        r = self.rmw(st, len(st) - 2)
        s = st[-3]
        if r != (0x7A, 6, True) or s.kind != "store" or not is_c(s.a[0], 0x7C):
            return False
        w = self.B[b.term[1]]
        if len(w.stmts) != 1 or w.stmts[0].kind != "load" or not is_c(w.stmts[0].a[0], 0x7A) or w.phis or w.term[0] != "br":
            return False
        busy = mk("and", 1, w.stmts[0].res, const(0x40, 1))
        t = w.term
        if t[1] is cmp("ne", busy, const(0, 1)) and t[2] == w.a:
            nx = t[3]
        elif t[1] is cmp("eq", busy, const(0, 1)) and t[3] == w.a:
            nx = t[2]
        else:
            return False
        c = self.B[nx]
        if c.pred != [w.a]:
            return False
        k = 0
        while k < len(c.stmts) and c.stmts[k].kind == "load" and c.stmts[k].space in ("ram", "flash"):
            k += 1
        if k < len(c.stmts) and c.stmts[k].kind == "load" and is_c(c.stmts[k].a[0], 0x78) and c.stmts[k].res.w == 2:
            res, cut = c.stmts[k].res, c.stmts[k + 1:]
        elif k + 1 < len(c.stmts) and is_c(c.stmts[k].a[0], 0x78) and is_c(c.stmts[k + 1].a[0], 0x79) and c.stmts[k + 1].kind == "load":
            res = raw("res", 2, ("ar", s.addr))
            lo_, hi_ = c.stmts[k].res, c.stmts[k + 1].res
            cut = c.stmts[k + 2:]
            self.replace(lambda x: byte(res, 0) if x is lo_ else byte(res, 1) if x is hi_ else None)
        else:
            return False
        v = s.a[1]
        ch = None
        if is_c(v) and v.args[0] & 0xF8 == 0x40:
            ch = const(v.args[0] & 7, 1)
        elif v.op == "or" and is_c(v.args[1], 0x40):
            x = v.args[0]
            if x.op == "and" and is_c(x.args[1], 7):
                ch = x.args[0]
        if ch is None:
            return False
        c.stmts = c.stmts[:k] + cut
        b.stmts = st[:-3] + [call("analogRead", s.addr, [ch], res)]
        # a pin number above 13 has had 14 taken off
        for g, vs in c.phis.items():
            vs[b.a] = vs.pop(w.a)
        b.term = ("jmp", nx)
        self.replace(lambda x: const(0, 1) if x is busy else None)      # after the wait it is known to be off
        return True

    # -- Serial.begin ---------------------------------------------------------------------------------------------------
    def serial_begin(self, b):
        st, ser = b.stmts, self.G.serial
        if ser is None:
            return False
        for i, s in enumerate(st):
            if s.kind != "store" or not is_c(s.a[0], 0xC0) or not is_c(s.a[1], 2) or i + 12 >= len(st):
                continue
            v = st[i + 1:i + 5]
            if not all(x.kind == "store" for x in v) or not is_c(v[0].a[0], 0xC5) or not is_c(v[1].a[0], 0xC4) or not is_c(v[2].a[0], ser + 24) or not is_c(v[3].a[0], 0xC2):
                continue
            seq = [self.rmw(st, i + 5 + 2 * k) for k in range(4)]
            if seq != [(0xC1, 4, True), (0xC1, 3, True), (0xC1, 7, True), (0xC1, 5, False)] or not is_c(v[2].a[1], 0):
                continue
            if not is_c(v[0].a[1]) or not is_c(v[1].a[1]) or not is_c(v[3].a[1]):
                continue
            ub = v[0].a[1].args[0] << 8 | v[1].a[1].args[0]
            hits = [bd for bd in BAUDS if (16000000 // 4 // bd - 1) // 2 == ub and bd != 57600]
            baud = hits[0] if hits else 16000000 // 4 // (2 * ub + 1)
            if (16000000 // 4 // baud - 1) // 2 != ub:
                continue
            b.stmts = st[:i] + [call("_ZN14HardwareSerial5beginEmh", s.addr, [const(baud, 4), v[3].a[1]])] + st[i + 13:]
            return True
        return False

    # -- delay ------------------------------------------------------------------------------------------------------------
    def is_micros(self, s):
        return s.kind == "call" and s.info and self.G.summ[s.info].lib and self.G.summ[s.info].lib.name == "micros"

    def delay(self, b):
        """start = micros(); while (ms) { if (micros() - start >= 1000) { ms--; start += 1000; } }"""
        if not b.stmts or not self.is_micros(b.stmts[-1]) or b.term[0] != "jmp":
            return False
        t0 = b.stmts[-1].res
        h = self.B[b.term[1]]
        if len(h.stmts) != 1 or not self.is_micros(h.stmts[0]) or h.term[0] != "br" or t0 is None:
            return False
        now = h.stmts[0].res
        K = const(1000, 4)
        # one millisecond: a single wait
        for start in [t0] + [raw("phi", 4, h.a, g) for g in h.phis if len(g) == 4]:
            d = mk("sub", 4, now, start)
            if h.term[1] is cmp("ult", d, K):
                back, on = h.term[2], h.term[3]
            elif h.term[1] is cmp("uge", d, K):
                back, on = h.term[3], h.term[2]
            else:
                continue
            if back != h.a:
                continue
            if start is t0:
                if h.phis:
                    return False
                return self.set_delay(b, h.a, on, const(1, 4), {t0, now}, {h.a})
            if h.phis[start.args[1]].get(b.a) is not t0:
                continue
            n = self.B[on]
            if n.stmts or n.phis or n.term[0] != "br":
                return False
            for g in h.phis:
                ms = raw("phi", len(g), h.a, g)
                if ms is start:
                    continue
                one = const(1, ms.w)
                if n.term[1] is cmp("eq", ms, one):
                    out, again = n.term[2], n.term[3]
                elif n.term[1] is cmp("ne", ms, one):
                    out, again = n.term[3], n.term[2]
                else:
                    continue
                if again != h.a or h.phis[start.args[1]].get(n.a) is not mk("add", 4, start, K) or (
                        h.phis[g].get(n.a) is not mk("add", ms.w, ms, const(-1, ms.w)) and not (is_c(h.phis[g].get(n.a), 1) and is_c(h.phis[g][b.a], 2))):
                    continue
                init = h.phis[g][b.a]
                if len(h.phis) != 2:
                    return False
                return self.set_delay(b, n.a, out, mk("zext", 4, init), {t0, now, start, ms}, {h.a, n.a})
        return False

    def set_delay(self, b, frm, to, ms, gone, blks):
        for a, q in self.B.items():     # the loop's own variables must not matter afterwards
            if a in blks:
                continue
            xs = [x for s in q.stmts for x in s.a if isinstance(x, E)] + ([q.term[1]] if q.term[0] in ("br", "sw") else [])
            for g, v in q.phis.items():
                xs += [x for p, x in v.items() if p not in blks or True]
            if any(gone & x.deps for x in xs):
                return False
        b.stmts[-1] = call("delay", b.stmts[-1].addr, [ms])
        for v in self.B[to].phis.values():
            v[b.a] = v.pop(frm)
        b.term = ("jmp", to)
        return True

    # -- x = condition ? 1 : 0 ---------------------------------------------------------------------------------------------
    def select(self, m):
        """A merge of 1 and 0 chosen by a branch is the branch's condition itself."""
        if len(m.pred) != 2 or not m.phis:
            return False
        B = self.B
        for p, q in (m.pred, m.pred[::-1]):
            P, Q = B[p], B[q]
            if P.term[0] == "br" and m.a in P.term[2:] and q in P.term[2:] and not Q.stmts and not Q.phis and Q.pred == [p] and Q.term[0] == "jmp":
                head, tv, fv = P, (p if P.term[2] == m.a else q), (p if P.term[3] == m.a else q)
            elif Q.term[0] == P.term[0] == "jmp" and P.pred == Q.pred and len(P.pred) == 1 and not P.stmts and not Q.stmts and B[P.pred[0]].term[0] == "br":
                head = B[P.pred[0]]
                if {head.term[2], head.term[3]} != {p, q}:
                    continue
                tv, fv = head.term[2], head.term[3]
            else:
                continue
            c = head.term[1]
            sub = {}
            for g, v in m.phis.items():
                x, y = v[tv], v[fv]
                if not (is_c(x) and is_c(y) and {x.args[0], y.args[0]} == {0, 1}):
                    return False
                sub[raw("phi", len(g), m.a, g)] = mk("b2i", len(g), c if x.args[0] else mk("not", 0, c))
            # values the condition uses must still be the same at the uses: only when the merge is a new block
            m.phis = {}
            head.term = ("jmp", m.a)
            self.replace(lambda x: sub.get(x))
            return True
        return False

    # -- Serial.print of a signed number --------------------------------------------------------------------------------------
    def print_signed(self, b):
        """if (n < 0) { write('-'); n = -n; } printNumber(n)   ->   print(n)"""
        if b.term[0] != "br":
            return False
        c = b.term[1]
        for neg, m in ((b.term[2], b.term[3]), (b.term[3], b.term[2])):
            N, M = self.B[neg], self.B[m]
            if N.pred != [b.a] or N.term != ("jmp", m) or len(N.stmts) != 1 or sorted(M.pred) != sorted([b.a, neg]) or not M.stmts:
                continue
            w, pr = N.stmts[0], M.stmts[0]
            nm = lambda s: self.G.summ[s.info].lib.name if s.kind == "call" and s.info and self.G.summ[s.info].lib else None
            if nm(w) != "_ZN14HardwareSerial5writeEh" or nm(pr) != "_ZN5Print11printNumberEmh":
                continue
            if not any(is_c(x, 0x2D) for x in w.a) or len(M.phis) != 1:
                continue
            g, vs = next(iter(M.phis.items()))
            me = raw("phi", len(g), m, g)
            n, minus = vs[b.a], vs[neg]
            want = cmp("slt", n, const(0, 4))
            if c is not (want if neg == b.term[2] else mk("not", 0, want)):
                if n.op != "sext" or c is not cmp("slt" if neg == b.term[2] else "sge", n.args[0], const(0, n.args[0].w)):
                    continue
            if minus is not mk("neg", 4, n) or not pr.a or pr.a[0] is not me or self.uses(me) != 1 or (pr.res is not None and self.uses(pr.res)):
                continue
            lib = self.G.summ[pr.info].lib
            ps = [p for p in lib.params if "r" in p]
            base = next((v for p, v in zip(ps, pr.a) if p["n"] == "base"), None)
            if base is None:
                base = next((const(p["c"], 1) for p in lib.params if p["n"] == "base" and "c" in p), None)
            if base is None:
                continue
            b.stmts.append(call("_ZN5Print5printEii" if n.op == "sext" and n.args[0].w == 2 else "_ZN5Print5printEli", pr.addr, [n.args[0] if n.op == "sext" and n.args[0].w == 2 else n, mk("zext", 2, base)], None, self.G.target(pr)))
            M.stmts = M.stmts[1:]
            M.phis = {}
            b.term = ("jmp", m)
            return True
        return False

    def name_of(self, s):
        return self.G.summ[s.info].lib.name if s.kind == "call" and s.info and self.G.summ[s.info].lib else None

    def whole_millis(self, b):
        """The clock is read a byte at a time between cli and sei; it is one number."""
        t, st = self.G.syms.get("timer0_millis"), b.stmts
        if t is None:
            return
        i = 0
        while i + 3 < len(st):
            q = st[i:i + 4]
            if all(s.kind == "load" and s.space == "ram" and s.res.w == 1 and is_c(s.a[0], t + k) for k, s in enumerate(q)):
                r = raw("res", 4, ("ms", q[0].addr))
                sub = {s.res: byte(r, k) for k, s in enumerate(q)}
                st[i:i + 4] = [S("load", q[0].addr, r, [const(t, 2)], "ram")]
                self.replace(lambda x: sub.get(x))
            elif all(s.kind == "load" and s.space == "ram" and s.res.w == 2 and is_c(s.a[0], t + 2 * k) for k, s in enumerate(q[:2])):
                r = raw("res", 4, ("ms", q[0].addr))
                sub = {q[0].res: lo(r, 2), q[1].res: lo(mk("shr", 4, r, const(16, 1)), 2)}
                st[i:i + 2] = [S("load", q[0].addr, r, [const(t, 2)], "ram")]
                self.replace(lambda x: sub.get(x))
            i += 1

    def isr_frame(self):
        """Keeping the flags safe is the compiler's job in an interrupt handler."""
        if not self.l.f.isr:
            return
        first = next((s for s in self.B[self.l.f.entry].stmts[:1] if s.kind == "load" and s.space == "io" and is_c(s.a[0], SREG)), None)
        if not first:
            return
        ends = [b for b in self.B.values() if b.term[0] == "ret"]
        if ends and all(b.stmts and b.stmts[-1].kind == "store" and is_c(b.stmts[-1].a[0], SREG) and b.stmts[-1].a[1] is first.res for b in ends) and self.uses(first.res) == len(ends):
            for b in ends:
                b.stmts.pop()
            self.B[self.l.f.entry].stmts.remove(first)

    # -- loops -----------------------------------------------------------------------------------------------------------------
    def self_loop(self, b):
        """b runs into a block that only repeats itself. Returns (that block, where it leaves to, the condition for going on)."""
        b = self.before_loop(b)
        if b.term[0] != "jmp":
            return None
        h = self.B[b.term[1]]
        if h.a == b.a or h.term[0] != "br" or sorted(h.pred) != sorted([b.a, h.a]):
            return None
        if h.term[2] == h.a:
            return h, h.term[3], h.term[1], b
        if h.term[3] == h.a:
            return h, h.term[2], mk("not", 0, h.term[1]) if h.term[1].op not in ("eq", "ne") else cmp("ne" if h.term[1].op == "eq" else "eq", *h.term[1].args), b
        return None

    def leave(self, b, h, x):
        for v in self.B[x].phis.values():
            v[b.a] = v.pop(h.a)
        b.term = ("jmp", x)
        del self.B[h.a]

    def wait(self, b):
        """A loop that only counts is there to pass time."""
        k = self.self_loop(b)
        if not k or k[0].stmts or len(k[0].phis) != 1:
            return False
        h, x, c, b = k
        g, v = next(iter(h.phis.items()))
        n, me = v[b.a], raw("phi", len(g), h.a, g)
        nx = v[h.a]
        if nx.op != "add" or nx.args[0] is not me or not is_c(nx.args[1], (1 << 8 * me.w) - 1) or c is not cmp("ne", me, const(1, me.w)):
            return False
        if any(me in e.deps for a, q in self.B.items() if a != h.a for e in self.of(q)):
            return False
        cost = {"sbiw": 2, "adiw": 2, "brne": 2, "rjmp": 2, "breq": 1, "brcc": 2, "brcs": 1}
        per = sum(cost.get(i.op, 1) for i in h.insns)
        if is_c(n):
            cyc = per * (n.args[0] or 1 << 8 * n.w)
            if per == 4 and n.w == 2 and (n.args[0] + 5) % 4 == 0:
                s = call("delayMicroseconds", h.a, [const((n.args[0] + 5) // 4, 2)])
            else:
                ms = (cyc + 8) / 16000
                near = round(ms) if abs(ms - round(ms)) < 0.0005 * max(ms, 1) and ms >= 0.9 else None
                us = round((cyc + 1) / 16)
                txt = f"_delay_ms({near});" if near else f"_delay_us({us});" if us and abs(cyc + 1 - 16 * us) <= 3 else f"__builtin_avr_delay_cycles({cyc});"
                s = S("raw", h.a, None, [], None, txt)
        elif per == 4 and n.w == 2 and self.wait_us(b, h, x, n):
            return True
        elif per == 4 and n.w == 2:
            s = S("raw", h.a, None, [n], None)
            s.info = Text("_delay_loop_2", s)
        elif per == 3 and n.w == 1:
            s = S("raw", h.a, None, [n], None)
            s.info = Text("_delay_loop_1", s)
        else:
            return False
        b.stmts.append(s)
        self.leave(b, h, x)
        return True

    def wait_us(self, b, h, x, n):
        """if (us > 1) { count us * 4 - 5 }   ->   delayMicroseconds(us)"""
        if n.op != "add" or not is_c(n.args[1], 65531) or n.args[0].op != "shl" or not is_c(n.args[0].args[1], 2) or b.stmts or len(b.pred) != 1:
            return False
        us, p = n.args[0].args[0], self.B[b.pred[0]]
        lt = cmp("ult", us, const(2, 2))
        if p.term[0] != "br" or not (p.term[1] is lt and p.term[2] == x or p.term[1] is mk("not", 0, lt) and p.term[3] == x):
            return False
        if any(v[p.a] is not v[h.a] for v in self.B[x].phis.values()):
            return False
        p.stmts.append(call("delayMicroseconds", h.a, [us]))
        self.leave(b, h, x)
        p.term = ("jmp", x)
        return True

    def of(self, q):
        """Every expression in a block."""
        out = [x for s in q.stmts for x in s.a if isinstance(x, E)] + ([q.term[1]] if q.term[0] in ("br", "sw") else [])
        for v in q.phis.values():
            out += v.values()
        if q.term[0] == "ret" and self.l.f.rets:
            out += [self.l.out[q.a]["r"][r] for r in self.l.f.rets]
        return out

    def shift_loop(self, b):
        """The chip shifts one bit at a time; a counted loop of shifts is one shift."""
        k = self.self_loop(b)
        if not k or k[0].stmts or len(k[0].phis) != 2:
            return False
        h, x, c, b = k
        for g in h.phis:
            cnt = raw("phi", len(g), h.a, g)
            if c is not cmp("ne", cnt, const(1, cnt.w)) or h.phis[g][h.a] is not mk("add", cnt.w, cnt, const(-1, cnt.w)) or not is_c(h.phis[g][b.a]):
                continue
            n = h.phis[g][b.a].args[0]
            g2 = next(q for q in h.phis if q is not g)
            v = raw("phi", len(g2), h.a, g2)
            nx, x0 = h.phis[g2][h.a], h.phis[g2][b.a]
            if nx.op not in ("shl", "shr", "sar") or nx.args[0] is not v or not is_c(nx.args[1]) or not n:
                return False
            s = nx.args[1].args[0]
            if s * n >= 8 * v.w:
                return False
            sh = lambda t: mk(nx.op, v.w, x0, const(t, 1)) if t else x0
            self.leave(b, h, x)
            after, before = sh(s * n), sh(s * (n - 1))
            last, one = const(1, cnt.w), const(0, cnt.w)
            nc = mk("add", cnt.w, cnt, const(-1, cnt.w))
            self.replace(lambda e: after if e is nx else before if e is v else one if e is nc else last if e is cnt else None)
            return True
        return False

    def pulse_in(self, b):
        """n = countPulseASM(...); if (n) n = clock cycles to microseconds   ->   pulseIn"""
        if not b.stmts or self.name_of(b.stmts[-1]) != "countPulseASM" or b.term[0] != "br":
            return False
        s = b.stmts[-1]
        r, z = s.res, const(0, 4)
        if r is None or len(s.a) != 4 or not all(is_c(x) for x in s.a[:3]):
            return False
        port, bit, st = (x.args[0] for x in s.a[:3])
        p = pin_of(port, bit.bit_length() - 1) if bit and bit & bit - 1 == 0 and port in (0x23, 0x26, 0x29) else None
        if not p or st not in (0, bit):
            return False
        for t, m, o in ((b.term[2], b.term[3], "ne"), (b.term[3], b.term[2], "eq")):
            T, M = self.B[t], self.B[m]
            if b.term[1] is cmp(o, r, z) and T.pred == [b.a] and not T.stmts and T.term == ("jmp", m) and len(M.phis) == 1:
                g, v = next(iter(M.phis.items()))
                if v[t] is mk("and", 4, mk("add", 4, r, const(1, 4)), const(0xFFFFFFF, 4)) and (v[b.a] is r or is_c(v[b.a], 0)):
                    v[b.a] = r
                    del v[t]
                    b.term = ("jmp", m)
                    b.stmts[-1] = call("pulseIn", s.addr, [const(p[1], 1), const(int(st != 0), 1), s.a[3]], r)
                    return True
        return False

    def index_loops(self):
        """A pointer that walks along a table from its start is really  table[i]."""
        for a, h in list(self.B.items()):
            while self.index_loop(a, h):
                pass

    def index_loop(self, a, h):
        steady = {}         # counters: regs -> (where from, where round, start, step)
        for g, v in h.phis.items():
            if len(g) != 2 or len(v) != 2:
                continue
            p = raw("phi", 2, a, g)
            back = [q for q in v if v[q].op == "add" and v[q].args[0] is p and is_c(v[q].args[1])]
            start = [q for q in v if is_c(v[q])]
            if len(back) == len(start) == 1:
                steady[g] = back[0], start[0], v[start[0]].args[0], v[back[0]].args[1].args[0]
        unit = next((g for g, (b, s, x, k) in steady.items() if x == 0 and k == 1), None)
        for g, (back, start, base, k) in steady.items():
            p = raw("phi", 2, a, g)
            if g == unit or not 0 < k <= 512:
                continue
            table = self.G.in_ram(base) or base >= 0x40 and any(s.kind == "load" and s.space == "flash" and p in s.a[0].deps for b in self.B.values() for s in b.stmts)
            used = any(s.kind in ("load", "store") and p in s.a[0].deps for b in self.B.values() for s in b.stmts)
            if not (table and used) and not (unit and k > 1 and used):
                continue
            g2 = unit or (("i", g),) * 2
            i = raw("phi", 2, a, g2)
            sc = i if k == 1 else mk("shl", 2, i, const(k.bit_length() - 1, 1)) if k & k - 1 == 0 else mk("mul", 2, i, const(k, 2))
            full = mk("add", 2, sc, const(base, 2)) if base else sc
            ends = {}
            for b in self.B.values():
                for e in self.of(b):
                    if p in e.deps:
                        for y in walk(e):
                            if y.op in ("eq", "ne") and y.args[0] is p and is_c(y.args[1]) and (y.args[1].args[0] - base) % k == 0:
                                ends[y] = cmp(y.op, i, const((y.args[1].args[0] - base) // k, 2))
            if not unit:
                h.phis[g2] = {start: const(0, 2), back: mk("add", 2, i, const(1, 2))}
            del h.phis[g]
            self.replace(lambda e: ends.get(e) or (full if e is p else None))
            return True
        return False

    def count_up(self):
        """Test the counter after it has moved on, the way a for loop is written."""
        sub = {}
        for a, h in self.B.items():
            for g, v in h.phis.items():
                p = raw("phi", len(g), a, g)
                for q, x in v.items():
                    if q in self.B and x.op == "add" and x.args[0] is p and is_c(x.args[1]) and self.l.num.get(q, 0) >= self.l.num.get(a, 0) and self.B[q].term[0] == "br":
                        c = self.B[q].term[1]
                        if c.op in ("eq", "ne") and c.args[0] is p and is_c(c.args[1]):
                            c = raw(c.op, 0, x, const(c.args[1].args[0] + x.args[1].args[0], p.w))
                            self.B[q].term = ("br", c, *self.B[q].term[2:])

    # -- text and numbers sent to Serial ---------------------------------------------------------------------------------------
    def digits(self, b):
        """buf[last] = 0; do { *--p = '0' + n % 10; n /= 10; } while (n);   ->   p = digits(n)"""
        if not b.stmts or b.term[0] != "jmp":
            return False
        z = b.stmts[-1]
        h = self.B[b.term[1]]
        if z.kind != "store" or not is_c(z.a[1], 0) or z.a[1].w != 1 or z.a[0].op != "add" or z.a[0].args[0].op != "sp":
            return False
        if len(h.phis) != 2 or len(h.stmts) != 1 or h.term[0] != "br" or sorted(h.pred) != sorted([b.a, h.a]):
            return False
        gp = [g for g in h.phis if len(g) == 2 and h.phis[g][b.a] is z.a[0]]
        gn = [g for g in h.phis if len(g) == 4]
        if len(gp) != 1 or len(gn) != 1:
            return False
        p, n = raw("phi", 2, h.a, gp[0]), raw("phi", 4, h.a, gn[0])
        q, m1 = mk("udiv", 4, n, const(10, 4)), mk("add", 2, p, const(-1, 2))
        s = h.stmts[0]
        if s.kind != "store" or s.a[0] is not m1 or s.a[1] is not mk("add", 1, byte(mk("umod", 4, n, const(10, 4)), 0), const(48, 1)):
            return False
        if h.phis[gp[0]][h.a] is not m1 or h.phis[gn[0]][h.a] is not q:
            return False
        if h.term[1] is cmp("ne", q, const(0, 4)) and h.term[2] == h.a:
            x = h.term[3]
        elif h.term[1] is cmp("eq", q, const(0, 4)) and h.term[3] == h.a:
            x = h.term[2]
        else:
            return False
        r = raw("res", 2, ("digits", z.addr))
        b.stmts[-1] = S("digits", z.addr, r, [h.phis[gn[0]][b.a]])
        for v in self.B[x].phis.values():
            v[b.a] = v.pop(h.a)
        b.term = ("jmp", x)
        del self.B[h.a]
        none = cmp("eq", p, const(1, 2)), cmp("ne", p, const(1, 2))       # "is there any text?": always
        self.replace(lambda e: r if e is m1 else const(0, 0) if e is none[0] else TRUE if e is none[1] else None)
        return True

    def before_loop(self, b):
        """Give a loop that is entered straight from a branch, or from several places, a place of its own to start from."""
        for h in succs(b.term):
            H = self.B.get(h)
            if H and h not in self.placed and h in H.pred and len(set(H.pred)) == len(H.pred) > 2 and h + 1 not in self.B and h != b.a and all(self.B[p].term[0] in ("br", "jmp") for p in H.pred):
                n = self.B[h + 1] = Block(h + 1)
                self.placed |= {h, h + 1}
                n.pred, n.succ, n.term, H.pred = [p for p in H.pred if p != h], [h], ("jmp", h), [h, h + 1]
                for g, v in H.phis.items():
                    out = {p: v.pop(p) for p in n.pred}
                    k = next((k for k, o in n.phis.items() if o == out and len(k) == len(g)), g)
                    n.phis[k] = out
                    v[h + 1] = raw("phi", len(g), h + 1, k)
                for p in n.pred:
                    q = self.B[p]
                    if q.term[0] == "br":
                        q.term = ("br", q.term[1], *[h + 1 if x == h else x for x in q.term[2:]])
                    else:
                        q.term = ("jmp", h + 1)
                    q.succ = [h + 1 if x == h else x for x in q.succ]
                self.l.out[h + 1] = self.l.out[b.a]
                for g, v in list(H.phis.items()):       # does not change inside the loop
                    me = raw("phi", len(g), h, g)
                    if v[h] is me:
                        y = v[h + 1]
                        del H.phis[g]
                        self.replace(lambda x: y if x is me else None)
                return n
        if b.term[0] != "br":
            return b
        for h in b.term[2:]:
            H = self.B[h]
            if h in self.placed and H.pred == [b.a] and H.term[0] == "jmp" and not H.stmts:
                return H
            if h != b.a and sorted(H.pred) == sorted([b.a, h]) and h + 1 not in self.B and b.term[2] != b.term[3]:
                n = self.B[h + 1] = Block(h + 1)
                self.placed.add(h + 1)
                n.term, n.pred, n.succ = ("jmp", h), [b.a], [h]
                b.term = ("br", b.term[1], *[h + 1 if x == h else x for x in b.term[2:]])
                H.pred[H.pred.index(b.a)] = h + 1
                b.succ = [h + 1 if x == h else x for x in b.succ]
                for v in H.phis.values():
                    v[h + 1] = v.pop(b.a)
                self.l.out[h + 1] = self.l.out[b.a]
                return n
        return b

    def strlen(self, b):
        """for (q = s; *q; q++);  -> strlen(s)"""
        b = self.before_loop(b)
        if b.term[0] != "jmp":
            return False
        h = self.B[b.term[1]]
        if len(h.phis) != 1 or len(h.stmts) != 1 or h.term[0] != "br" or sorted(h.pred) != sorted([b.a, h.a]):
            return False
        g, v = next(iter(h.phis.items()))
        q, s = raw("phi", 2, h.a, g), h.stmts[0]
        if len(g) != 2 or s.kind != "load" or s.space != "ram" or s.res.w != 1 or s.a[0] is not q or v[h.a] is not mk("add", 2, q, const(1, 2)):
            return False
        if h.term[1] is cmp("ne", s.res, const(0, 1)) and h.term[2] == h.a:
            x = h.term[3]
        elif h.term[1] is cmp("eq", s.res, const(0, 1)) and h.term[3] == h.a:
            x = h.term[2]
        else:
            return False
        if self.uses(s.res) != 1:
            return False
        start = v[b.a]
        r = raw("res", 2, ("len", s.addr))
        b.stmts.append(call("strlen", s.addr, [start], r))
        for w in self.B[x].phis.values():
            w[b.a] = w.pop(h.a)
        b.term = ("jmp", x)
        del self.B[h.a]
        end, dif = mk("add", 2, start, r), mk("sub", 2, q, start)
        self.replace(lambda e: r if e is dif else end if e is q else None)
        return True

    def print_str(self, b):
        """if (s) write(s, strlen(s))  ->  print(s)"""
        made = {s.res for c in self.B.values() for s in c.stmts if s.kind == "digits"}
        for i, (l, p) in enumerate(zip(b.stmts, b.stmts[1:])):      # digits are always there, so the test is gone
            if self.name_of(l) == "strlen" and self.name_of(p) in ("_ZN5Print5writeEPKhj", "_ZN5Print5writeEPKcj") and self.uses(l.res) == 1 and p.a[-1] is l.res and p.a[-2] is l.a[0]:
                x = l.a[0]
                vs = self.B[x.args[0]].phis.get(x.args[1], {}).values() if x.op == "phi" and x.args[0] in self.B else [x]
                if vs and all(v in made for v in vs) and (p.res is None or not self.uses(p.res)):
                    b.stmts[i:i + 2] = [call("_ZN5Print5printEPKc", p.addr, [x], None, self.G.target(p))]
                    return True
        if b.term[0] != "br":
            return False
        for w, j, op in ((b.term[2], b.term[3], "ne"), (b.term[3], b.term[2], "eq")):
            W = self.B[w]
            if W.pred != [b.a] or W.term != ("jmp", j) or W.phis or len(W.stmts) != 2 or self.B[j].phis:
                continue
            l, p = W.stmts
            if self.name_of(l) != "strlen" or self.name_of(p) not in ("_ZN5Print5writeEPKhj", "_ZN5Print5writeEPKcj") or self.uses(l.res) != 1:
                continue
            s = l.a[0]
            if len(p.a) < 2 or p.a[-2] is not s or p.a[-1] is not l.res or b.term[1] is not cmp(op, s, const(0, 2)):
                continue
            if p.res is not None and self.uses(p.res):
                continue
            b.stmts.append(call("_ZN5Print5printEPKc", p.addr, [s], None, self.G.target(p)))
            b.term = ("jmp", j)
            return True
        return False

    def print_number(self, b):
        """print(digits(n))  ->  print(n)"""
        if not b.stmts:
            return False
        for i, s in enumerate(b.stmts):
            if self.name_of(s) not in ("_ZN5Print5printEPKc", "_ZN5Print5writeEPKc"):
                continue
            x = s.a[-1]
            if x.op == "res" and self.uses(x) == 1:
                d = next(((c, k) for c in self.B.values() for k, q in enumerate(c.stmts) if q.kind == "digits" and q.res is x), None)
                if not d:
                    continue
                n = d[0].stmts[d[1]].a[0]
                b.stmts[i] = call("_ZN5Print11printNumberEmh", s.addr, [n, const(10, 1)], None, self.G.target(s))
                del d[0].stmts[d[1]]
                return True
            if x.op == "phi" and i == 0 and x.args[0] == b.a and self.uses(x) == 1 and len(b.phis) == 1:
                vs = b.phis[x.args[1]]
                ds = {p: q for p in vs for q in self.B[p].stmts if q.kind == "digits" and q.res is vs[p] and self.B[p].term[0] == "jmp"}
                if len(ds) != len(vs):
                    continue
                g = (("n", s.addr),) * 4
                b.phis = {g: {p: q.a[0] for p, q in ds.items()}}
                for p, q in ds.items():
                    self.B[p].stmts.remove(q)
                b.stmts[0] = call("_ZN5Print11printNumberEmh", s.addr, [raw("phi", 4, b.a, g), const(10, 1)], None, self.G.target(s))
                return True
        return False

    def short_wait(self, b):
        """if (us > 1) loop(us * 4 - 5)   ->   delayMicroseconds(us)"""
        if b.term[0] != "br":
            return False
        for w, j, op in ((b.term[2], b.term[3], "uge"), (b.term[3], b.term[2], "ult")):
            W = self.B[w]
            if W.pred != [b.a] or W.term != ("jmp", j) or W.phis or len(W.stmts) != 1 or self.B[j].phis:
                continue
            s, c = W.stmts[0], b.term[1]
            if s.kind == "raw" and getattr(s.info, "name", "") == "_delay_loop_2" and c.op == op and is_c(c.args[1], 2) and c.args[0].w == 2:
                x = c.args[0]
                if s.a[0] is mk("add", 2, mk("shl", 2, x, const(2, 1)), const(-5, 2)):
                    b.stmts.append(call("delayMicroseconds", s.addr, [x]))
                    b.term = ("jmp", j)
                    return True
        return False

    def print_choice(self, b):
        """Digits made in several places and printed in one: there is always some text, and the sign belongs to the number."""
        if b.term[0] == "br" and b.term[1].op in ("eq", "ne") and is_c(b.term[1].args[1], 0):
            x = b.term[1].args[0]
            if x.op == "phi" and x.args[0] == b.a:
                made = {s.res for c in self.B.values() for s in c.stmts if s.kind == "digits"}
                if all(v in made for v in b.phis.get(x.args[1], {0: None}).values()):
                    b.term = ("br", TRUE if b.term[1].op == "ne" else const(0, 0), *b.term[2:])
                    return True
        return False

    def print_float(self, b):
        """printFloat() copied into the sketch: tests for nan, inf and ovf, then the number in two parts."""
        t = b.term
        if t[0] != "br" or t[1].op not in ("eq", "ne") or t[1].args[0].op != "funord" or t[1].args[0].args[0] is not t[1].args[0].args[1]:
            return False
        x, p = t[1].args[0].args[0], self.G.p
        PR = ("_ZN5Print5printEPKc", "_ZN5Print5writeEPKc", "_ZN5Print11printNumberEmh", "_ZN5Print5printEmi", "_ZN5Print5printEji")
        W = ("_ZN14HardwareSerial5writeEh", "_ZN5Print5writeEh")

        def text(v):
            return bytes(p.ram_init.get(v.args[0] + k, 0) for k in range(4)) in (b"nan\0", b"inf\0", b"ovf\0") if is_c(v) else None

        def fits(s):
            return s.kind == "let" or s.kind == "call" and (self.name_of(s) in PR or self.name_of(s) in W) and (s.res is None or not self.uses(s.res))
        R, ends = set(), None
        for _ in range(40):
            out = {q for r in R | {b.a} for q in succs(self.B[r].term)} - R - {b.a}
            if len(out) == 1 and any(self.name_of(s) == "_ZN5Print11printNumberEmh" for r in R for s in self.B[r].stmts):
                ends = next(iter(out))
                break
            nx = [q for q in out if set(self.B[q].pred) <= R | {b.a} and all(fits(s) for s in self.B[q].stmts) and self.B[q].term[0] in ("jmp", "br")]
            if not nx:
                return False
            R.add(min(nx, key=lambda q: self.l.rpo.index(q) if q in self.l.rpo else 0))
        if ends is None:
            return False
        calls = [s for r in R for s in self.B[r].stmts if s.kind == "call"]
        numbers = [s for s in calls if self.name_of(s) == "_ZN5Print11printNumberEmh"]
        chars = [s.a[-1].args[0] if is_c(s.a[-1]) else None for s in calls if self.name_of(s) in W]
        words = [s.a[-1] for s in calls if self.name_of(s) in PR[:2]]
        words = [v for w in words for v in (self.B[w.args[0]].phis[w.args[1]].values() if w.op == "phi" and w.args[0] in R else [w])]
        half = {f.args[1].args[0] for r in R for s in self.B[r].stmts for e in s.a if isinstance(e, E) for f in walk(e) if f.op == "fadd" and is_c(f.args[1])}
        to = [self.G.target(s) for s in calls]
        if len(half) != 1 or not words or not all(text(w) for w in words) or sorted(chars, key=str) not in ([], [45], [46], [45, 46]) or any(o != to[0] for o in to):
            return False
        r = struct.unpack("<f", struct.pack("<I", next(iter(half))))[0]
        d = next((d for d in range(8) if abs(r * 10 ** d - 0.5) < 1e-5), None)
        if d is None or len(numbers) != d + 1 or (46 in chars) != (d > 0) or not all(is_c(s.a[-1], 10) for s in numbers):
            return False
        X = self.B[ends]
        if any(len({v[q] for q in v if q in R or q == b.a}) != 1 for v in X.phis.values()):
            return False
        keep, was = snapshot(self.B), {k: {**o, "r": list(o["r"])} for k, o in self.l.out.items()}
        for v in X.phis.values():
            y = next(v[q] for q in v if q in R or q == b.a)
            for q in R:
                v.pop(q, None)
            v[b.a] = y
        b.stmts.append(call("_ZN5Print5printEdi", calls[0].addr, [x, const(d, 2)], None, to[0]))
        b.term = ("jmp", ends)
        self.merge()
        from .sketch import undefined
        if undefined(self.l):
            self.B.clear()
            self.B.update(keep)
            self.l.out = was
            self.l.order()
            return False
        return True

    def newline(self, b):
        """write("\\r\\n", 2)  ->  println()"""
        for i, s in enumerate(b.stmts):
            if self.name_of(s) in ("_ZN5Print5printEPKc", "_ZN5Print5writeEPKc") and s.a and is_c(s.a[-1]) and (s.res is None or not self.uses(s.res)):
                a = s.a[-1].args[0]
                if [self.G.p.ram_init.get(a + k) for k in range(3)] == [13, 10, 0]:
                    b.stmts[i] = call("_ZN5Print7printlnEv", s.addr, [], None, self.G.target(s))
                    return True
            if self.name_of(s) == "_ZN5Print5printEli" and len(s.a) >= 1 and s.info != "api:_ZN5Print5printEli" and (s.res is None or not self.uses(s.res)):
                lib = self.G.summ[s.info].lib
                v = dict(zip((p["n"] for p in lib.params if "r" in p), s.a))
                v.update({p["n"]: const(p["c"], p["w"]) for p in lib.params if "c" in p})
                n, base = next((v[k] for k in ("n", "num") if k in v), None), v.get("base")
                if n is not None and base is not None and n.op == "sext" and n.args[0].w == 2 and is_c(base):
                    b.stmts[i] = call("_ZN5Print5printEii", s.addr, [n.args[0], const(base.args[0], 2)], None, self.G.target(s))
                    return True
            if self.name_of(s) in ("_ZN5Print5writeEPKhj", "_ZN5Print5writeEPKcj") and len(s.a) >= 2 and is_c(s.a[-1], 2) and is_c(s.a[-2]):
                a = s.a[-2].args[0]
                if [self.G.p.ram_init.get(a + k) for k in range(3)] == [13, 10, 0] and (s.res is None or not self.uses(s.res)):
                    b.stmts[i] = call("_ZN5Print7printlnEv", s.addr, [], None, self.G.target(s))
                    return True
        return False

    # -- names for repeated calculations ------------------------------------------------------------------------------------------
    def name_values(self):
        """A calculation used in several places was a variable once: give it a name again."""
        l = self.l
        l.order()
        for n in range(40):
            seen = {}      # expression -> places
            for a in l.rpo:
                b = self.B[a]
                at = [(k, x) for k, s in enumerate(b.stmts) for x in s.a if isinstance(x, E)]
                if b.term[0] in ("br", "sw"):
                    at.append((len(b.stmts), b.term[1]))
                if b.term[0] == "ret" and self.l.f.rets:
                    at.append((len(b.stmts), cat([l.out[a]["r"][r] for r in l.f.rets])))
                for q in succs(b.term):
                    if q in self.B:
                        at += [(len(b.stmts) + 1, v[a]) for v in self.B[q].phis.values()]
                for s in b.stmts:       # array places stay readable as they are
                    if s.kind in ("load", "store") and s.space == "ram":
                        c, ts = split_addr(s.a[0])
                        if c is not None and self.G.in_ram(c) and ts:
                            k = next(k for k, q in enumerate(b.stmts) if q is s)
                            at.remove((k, s.a[0]))
                            at += [(k, t) for t in ts]
                for k, x in at:
                    for y in walk(x):
                        if y.w and weight(y) >= 2:
                            seen.setdefault(y, set()).add((a, k))
            best = None
            for y, ps in seen.items():
                if len(ps) < 2:
                    continue
                if best is None or weight(y) > weight(best):
                    best = y
            if best is None:
                return
            ps = seen[best]
            d = None
            for a, k in ps:
                d = a if d is None else self.nca(d, a)
            k = min([k for a, k in ps if a == d], default=len(self.B[d].stmts))
            k = min(k, len(self.B[d].stmts))
            r = raw("res", best.w, ("let", l.f.entry, n))
            self.replace(lambda x: r if x is best else None)
            self.B[d].stmts.insert(k, S("let", self.B[d].a, r, [best]))

    def nca(self, a, b):
        idom, up = self.l.idom, []
        x = a
        while True:
            up.append(x)
            if idom.get(x) in (None, x):
                break
            x = idom[x]
        while b not in up:
            b = idom[b]
        return b


OPS = {"add", "sub", "mul", "udiv", "umod", "sdiv", "smod", "and", "or", "xor", "shl", "shr", "sar", "fadd", "fsub", "fmul", "fdiv", "neg", "com", "cat", "b2i"}
_w = {}


def weight(e):
    """How much arithmetic e contains."""
    if e not in _w:
        if e.op == "sp" or any(isinstance(a, E) and a.op in ("sp", "junk", "init") for a in e.args):
            _w[e] = -99
        else:
            _w[e] = sum(max(weight(a), -99) for a in e.args if isinstance(a, E)) + (e.op in OPS)
    return _w[e]
