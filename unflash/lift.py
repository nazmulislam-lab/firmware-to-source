"""Turn one function's machine code into blocks of wide, typed-by-width statements in SSA form.

The machine works on 8-bit registers. We run each block symbolically, keep carry chains together so that ADD/ADC and
friends become one wide operation, and learn from the uses which registers travel together (hints), repeating until
nothing changes. Grouping only affects how the code looks: a wrong guess still means the same thing.
"""
from .avr import BRANCHES, SKIPS
from .expr import E, byte, cat, cmp, const, is_c, linear, mk, raw, subst, zext
from .program import Unsupported

SREG, SPL, SPH = 0x5F, 0x5D, 0x5E
IO16 = {0x78, 0x84, 0x86, 0x88, 0x8A, 0xC4, 0x41}
ARGS = list(range(8, 26))


class S:
    """A statement: load, store, call, ret, branch-free side effects. `res` is the value it produces, if any."""
    __slots__ = ("kind", "addr", "res", "a", "space", "info", "dev")

    def __init__(self, kind, addr, res=None, a=(), space=None, info=None):
        self.kind, self.addr, self.res, self.a, self.space, self.info = kind, addr, res, list(a), space, info
        self.dev = None         # the object a print goes to, when it is not Serial

    def __repr__(self):
        return f"{self.kind}{'' if self.space is None else '.' + self.space}@{self.addr if isinstance(self.addr, tuple) else hex(self.addr)} {self.res or ''} {self.a} {self.info or ''}"


class Block:
    def __init__(self, a):
        self.a = a
        self.insns = []
        self.stmts = []
        self.term = None      # ("jmp", t) ("br", cond, t, f) ("ret",) ("sw", idx, targets) ("halt",)
        self.succ = []
        self.pred = []
        self.phis = {}        # regs tuple -> {pred: value}


def rw(i, prog=None):
    """Registers (read, written) by one instruction, for liveness."""
    o, a, b = i.op, i.a, i.b
    if o in ("mov", "ldi", "lds", "in", "pop"):
        return ({b} if o == "mov" else set()), {a}
    if o == "movw":
        return {b, b + 1}, {a, a + 1}
    if o in ("add", "adc", "sub", "sbc", "and", "or", "eor"):
        if o in ("eor", "sub", "sbc") and a == b:
            return set(), {a}
        return {a, b}, {a}
    if o in ("cp", "cpc", "cpse"):
        return {a, b}, set()
    if o in ("subi", "sbci", "andi", "ori", "com", "neg", "swap", "inc", "dec", "asr", "lsr", "ror", "bld"):
        return {a}, {a}
    if o in ("cpi", "sbrc", "sbrs", "bst"):
        return {a}, set()
    if o in ("adiw", "sbiw"):
        return {a, a + 1}, {a, a + 1}
    if o.startswith("mul") or o.startswith("fmul"):
        return {a, b}, {0, 1}
    if o in ("out", "sts", "push"):
        return {b if o == "out" and False else a}, set()
    if o in ("ld", "ldd", "lpm", "elpm", "st", "std", "lpm0"):
        if o == "lpm0":
            return {30, 31}, {0}
        p = b[0] if isinstance(b, tuple) else b.strip("+-")
        r = {"X": 26, "Y": 28, "Z": 30}[p]
        rd = {r, r + 1}
        wr = {r, r + 1} if isinstance(b, str) and b[-1] == "+" or isinstance(b, str) and b[0] == "-" else set()
        if o in ("st", "std"):
            return rd | {a}, wr
        return rd, wr | {a}
    if prog and i.addr in prog.jt:
        return {30, 31}, set()
    if o == "icall":
        return {30, 31} | set(range(18, 26)), set()
    return set(), set()


class Chain:
    """A growing multi-byte add, subtract or right shift."""
    __slots__ = ("kind", "a", "b", "cin")

    def __init__(self, kind, a, b):
        self.kind, self.a, self.b, self.cin = kind, [a], [b], None


def cref(ch, i):
    return raw("cref", 1, ch, i)


class Lifter:
    def __init__(self, prog, func, summ):
        self.p, self.f, self.summ = prog, func, summ
        self.groups = {}        # block -> list of register tuples
        self.repl = {}          # (block, reg) -> ("const", v) | "idom"
        self.lgroups = {}       # first load address -> tuple of load addresses
        self.taken = {}         # branch address -> decided target
        self.fold_load = None
        self.norepl = set()     # registers kept as merges because their neighbour is one

    # -- control flow ------------------------------------------------------------------------------------------
    def build(self):
        f, ins = self.f, self.f.insns
        P = self.p
        lead = {f.entry}
        nxt = {}
        work, seen = [f.entry], set()
        while work:
            a = work.pop()
            if a in seen or a not in ins:
                continue
            seen.add(a)
            i = ins[a]
            n = a + i.size
            if i.op in BRANCHES or i.op in SKIPS:
                t = i.a if i.op in BRANCHES else n + P.insn(n).size
                if a in self.taken:
                    d = self.taken[a]
                    nxt[a] = [d]
                    lead.add(d)
                    work.append(d)
                else:
                    nxt[a] = [t, n]
                    lead |= {t, n}
                    work += [t, n]
            elif a in P.jt:
                nxt[a] = "sw"
                for t in P.jt[a][1]:
                    lead.add(t)
                    work.append(t)
            elif i.op in ("jmp", "rjmp"):
                if i.a not in ins or (i.a != f.entry and i.a in P.funcs):
                    nxt[a] = "tail"
                else:
                    nxt[a] = [i.a]
                    lead.add(i.a)
                    work.append(i.a)
            elif i.op in ("ret", "reti"):
                nxt[a] = "ret"
            elif i.op in ("call",) and i.a in P.funcs and self.summ[i.a].noret:
                nxt[a] = "noret"
            else:
                if n in P.funcs and n != f.entry and n not in ins:
                    nxt[a] = "fall"
                else:
                    work.append(n)
        self.blocks = {}
        for l in sorted(lead & seen):
            b = Block(l)
            a = l
            while True:
                i = ins[a]
                b.insns.append(i)
                if a in nxt:
                    break
                a += i.size
                if a in lead:
                    nxt[(l, "ft")] = a
                    break
            last = b.insns[-1].addr
            if last in nxt:
                b.succ = list(nxt[last]) if isinstance(nxt[last], list) else list(dict.fromkeys(P.jt[last][1])) if nxt[last] == "sw" else []
                b.end = nxt[last] if isinstance(nxt[last], str) else "flow"
            else:
                b.succ = [nxt[(l, "ft")]]
                b.end = "flow"
            self.blocks[l] = b
        for b in self.blocks.values():
            for s in dict.fromkeys(b.succ):
                self.blocks[s].pred.append(b.a)
        self.order()
        self.live()

    def order(self):
        seen, po = set(), []
        st = [(self.f.entry, iter(self.blocks[self.f.entry].succ))]
        seen.add(self.f.entry)
        while st:
            b, it = st[-1]
            for s in it:
                if s not in seen:
                    seen.add(s)
                    st.append((s, iter(self.blocks[s].succ)))
                    break
            else:
                po.append(b)
                st.pop()
        self.rpo = po[::-1]
        num = {b: i for i, b in enumerate(self.rpo)}
        self.num = num
        idom = {self.f.entry: self.f.entry}
        ch = True
        while ch:
            ch = False
            for b in self.rpo[1:]:
                n = None
                for p in self.blocks[b].pred:
                    if p in idom:
                        if n is None:
                            n = p
                        else:
                            x, y = p, n
                            while x != y:
                                while num[x] > num[y]:
                                    x = idom[x]
                                while num[y] > num[x]:
                                    y = idom[y]
                            n = x
                if idom.get(b) != n:
                    idom[b] = n
                    ch = True
        self.idom = idom

    def call_rw(self, i):
        t = i.a
        s = self.summ.get(t)
        if s is None:
            return set(), set()
        return set(s.args), set(s.clob) | {1}

    def live(self):
        P = self.p
        use, df = {}, {}
        for a, b in self.blocks.items():
            u, d = set(), set()
            for i in b.insns:
                if i.op in ("call", "rcall") and i.a != i.addr + i.size:
                    r, w = self.call_rw(i)
                elif i.op == "push" and (i.a < 18 or i.a in (28, 29)):
                    r, w = set(), set()
                else:
                    r, w = rw(i, P)
                    if i.op == "icall":
                        w = set(range(18, 28)) | {30, 31, 0, 1}
                u |= r - d
                d |= w
            if b.end == "ret":
                u |= set(self.f.rets) - d
            if b.end in ("tail", "fall"):
                t = b.insns[-1].a if b.end == "tail" else b.insns[-1].addr + b.insns[-1].size
                if t in self.summ:
                    u |= set(self.summ[t].args) - d
                    u |= (set(self.f.rets) - set(self.summ[t].clob)) - d
            use[a], df[a] = u, d
        self.livein = {a: set(use[a]) for a in self.blocks}
        ch = True
        while ch:
            ch = False
            for a in reversed(self.rpo):
                o = set()
                for s in self.blocks[a].succ:
                    o |= self.livein[s]
                n = use[a] | (o - df[a])
                if n != self.livein[a]:
                    self.livein[a] = n
                    ch = True

    # -- one pass of symbolic execution ------------------------------------------------------------------------
    def fin(self, e, memo=None):
        """Replace chain references by the finished wide operation."""
        def f(x):
            if x.op == "cref":
                return self.chain_byte(*x.args)
            return None
        if e.op != "cref" and not e.args:
            return e
        return subst(e, f, memo)

    def chain_val(self, ch):
        a = [self.fin(x) for x in ch.a]
        if ch.kind == "add":
            return mk("add", len(a), cat(a), cat([self.fin(x) for x in ch.b]))
        if ch.kind == "sub":
            return mk("sub", len(a), cat(a), cat([self.fin(x) for x in ch.b]))
        x = cat(a[::-1])
        return mk(ch.kind, len(a), x, const(1, 1))

    def chain_byte(self, ch, i):
        v = self.chain_val(ch)
        return byte(v, i if ch.kind in ("add", "sub") else v.w - 1 - i)

    def carry(self):
        """The C flag as a truth value."""
        k = self.C
        if k is None:
            raise Unsupported(f"carry flag used without a known source near {self.at:#x}")
        if k[0] == "bool":
            return self.fin(k[1])
        ch = k[1]
        if ch.kind == "sub":
            return cmp("ult", self.fin(cat(ch.a)), self.fin(cat(ch.b)))
        if ch.kind == "add":
            a, b = cat([self.fin(x) for x in ch.a]), cat([self.fin(x) for x in ch.b])
            if a is b:
                return cmp("slt", a, const(0, a.w))
            return cmp("ult", mk("add", a.w, a, b), a)
        return mk("ne", 0, mk("and", 1, self.fin(ch.a[-1]), const(1, 1)), const(0, 1))

    def cond(self, op, i):
        """The condition under which this branch is taken."""
        if op in ("brcs", "brcc"):
            c = self.carry()
            return c if op == "brcs" else mk("not", 0, c)
        if op in ("brts", "brtc"):
            if self.T is None:
                raise Unsupported("T flag used without a known source")
            c = self.fin(self.T)
            return c if op == "brts" else mk("not", 0, c)
        z = self.Z
        if z is None:
            raise Unsupported(f"flags used without a known source at {i.addr:#x}")
        if z[0] == "chain" and z[1].kind == "sub":
            a, b = cat([self.fin(x) for x in z[1].a]), cat([self.fin(x) for x in z[1].b])
            if op in ("breq", "brne"):
                return cmp("eq" if op == "breq" else "ne", a, b)
            if op in ("brlt", "brge"):
                return cmp("slt" if op == "brlt" else "sge", a, b)
            v = mk("sub", a.w, a, b)
        else:
            v = self.chain_val(z[1]) if z[0] == "chain" else self.fin(z[1])
            if z[0] == "chain" and op in ("brlt", "brge"):
                raise Unsupported(f"signed test of an addition at {i.addr:#x}")
            if z[0] == "chain" and z[1].kind == "add" and op in ("breq", "brne") and len(z[1].a) > 1 and not z[2]:
                v = byte(v, v.w - 1)      # adc does not accumulate Z
        zero = const(0, v.w)
        if op in ("breq", "brne"):
            return cmp("eq" if op == "breq" else "ne", v, zero)
        if op in ("brmi", "brpl", "brlt", "brge"):
            return cmp("slt" if op in ("brmi", "brlt") else "sge", v, zero)
        raise Unsupported(f"{op} at {i.addr:#x}")

    def run(self):
        self.out = {}
        self.bad = None          # a problem that a later pass may clear up
        self.phivals = {}
        for a in self.rpo:
            self.block(self.blocks[a])
        # fill in phis now that every block has been run
        for a in self.rpo:
            b = self.blocks[a]
            for regs in list(b.phis):
                for p in b.pred:
                    env = self.out[p]["r"]
                    b.phis[regs][p] = cat([env[r] for r in regs])

    def entry_env(self, b):
        f = self.f
        if b.a == f.entry:
            env = [raw("init", 1, r) for r in range(32)]
            env[1] = const(0, 1) if not f.isr else env[1]
            live = [r for r in sorted(self.livein[b.a]) if r in ARGS or r in (26, 27, 30, 31)]
            for r in live:          # arguments start at even registers, so an odd one belongs to the one before it
                if r % 2 and r - 1 in live and 8 <= r <= 25 and not any(len(g) > 1 and (r in g or r - 1 in g) for g in self.groups.get(b.a, ())):
                    self.groups.setdefault(b.a, []).append((r - 1, r))
            for g in self.regroup(b.a, live):
                v = raw("phi", len(g), f.entry, g, "param")
                for k, r in enumerate(g):
                    env[r] = byte(v, k)
            self.params = [g for g in self.regroup(b.a, live)]
            if b.pred:
                raise Unsupported("a function that jumps back to its first instruction")
            return {"r": env, "C": None, "Z": None, "T": None, "sp": 0, "slots": {}, "y": None}
        done = [p for p in b.pred if p in self.out]
        first = self.out[done[0]]
        if len(b.pred) == 1:
            o = self.out[b.pred[0]]
            return {**o, "r": list(o["r"]), "slots": dict(o["slots"])}
        o = self.out[self.idom[b.a]]
        env = list(o["r"])
        depth = {self.out[p]["sp"] for p in done}
        if len(depth) != 1:
            self.bad = "stack depth differs between paths"
        phis = []
        for r in range(32):
            if r not in self.livein[b.a]:
                env[r] = raw("junk", 1, b.a, r)
                continue
            k = self.repl.get((b.a, r)) if (b.a, r) not in self.norepl else None
            if k == "idom":
                continue
            if k:
                env[r] = const(k[1], 1)
                continue
            phis.append(r)
        for g in self.regroup(b.a, phis):
            v = raw("phi", len(g), b.a, g)
            b.phis[g] = {}
            for i, r in enumerate(g):
                env[r] = byte(v, i)
        slots = {}
        for p in done:
            for k, v in self.out[p]["slots"].items():
                slots.setdefault(k, v)
        same = lambda k: first[k] if all(self.out[p][k] == first[k] for p in done) and len(done) == len(b.pred) else None
        return {"r": env, "C": same("C"), "Z": same("Z"), "T": same("T"), "sp": first["sp"], "slots": slots}

    def regroup(self, blk, regs):
        left, out = set(regs), []
        for g in sorted(self.groups.get(blk, ()), key=lambda g: (-len(g), g)):
            if set(g) <= left:
                out.append(g)
                left -= set(g)
        return sorted(out + [(r,) for r in left])

    def block(self, b):
        st = self.entry_env(b)
        R = self.R = st["r"]
        self.C, self.Z, self.T = st["C"], st["Z"], st["T"]
        self.sp, self.slots = st["sp"], st["slots"]
        self.b = b
        self.pend = {}
        b.stmts = []
        cond = None
        for i in b.insns:
            self.at = i.addr
            cond = self.step(i, R) or cond
        memo = {}
        e = b.end
        if e == "flow":
            if len(b.succ) == 2 and cond is not None:
                b.term = ("br", self.fin(cond), b.succ[0], b.succ[1])
            else:
                b.term = ("jmp", b.succ[0])
                if cond is not None and b.insns[-1].addr not in self.taken:
                    pass
        elif e == "ret":
            b.term = ("ret",)
        elif e == "sw":
            base, ts = self.p.jt[b.insns[-1].addr]
            b.term = ("sw", mk("sub", 2, self.ptr(30), const(base, 2)), ts)
        elif e in ("tail", "fall"):
            t = b.insns[-1].a if e == "tail" else b.insns[-1].addr + b.insns[-1].size
            self.call(t, b.insns[-1].addr, R)
            b.term = ("ret",)
        else:
            b.term = ("halt",)
        for s in b.stmts:
            s.a = [self.fin(x, memo) if isinstance(x, E) else x for x in s.a]
        R = [self.fin(x, memo) for x in R]
        fz = {"C": None, "Z": None, "T": None}
        if self.C is not None:
            try:
                fz["C"] = ("bool", self.carry())
            except Unsupported:
                pass
        if self.Z is not None:
            z = self.Z
            if z[0] == "chain":
                fz["Z"] = ("chain", self.freeze(z[1]), z[2] if len(z) > 2 else False)
            else:
                fz["Z"] = ("val", self.fin(z[1]))
        if self.T is not None:
            fz["T"] = self.fin(self.T)
        self.out[b.a] = {"r": R, "sp": self.sp, "slots": {k: self.fin(v) for k, v in self.slots.items()}, **fz}

    def freeze(self, ch):
        n = Chain(ch.kind, None, None)
        n.a, n.b = [self.fin(x) for x in ch.a], [self.fin(x) for x in ch.b]
        return n

    def ptr(self, r):
        return self.fin(cat([self.fin(self.R[r]), self.fin(self.R[r + 1])]))

    def res(self, addr, w):
        return raw("res", w, addr)

    def load(self, addr, e, space):
        """A one-byte load, or its share of a wider one when an earlier pass saw the bytes used together."""
        e = self.fin(e)
        b = self.b
        if self.fold_load and space == "ram":
            v = self.fold_load(e)
            if v is not None:
                return v
        if space == "flash" and is_c(e):
            a = e.args[0]
            return const(self.p.code[a] if a < len(self.p.code) else 255, 1)
        g = self.lgroups.get(addr)
        if g:
            head = raw("res", len(g), g[0])
            if addr == min(g):      # the first of them to run
                b.stmts.append(S("load", addr, head, [mk("add", 2, e, const(-g.index(addr), 2))], space))
                b.stmts[-1].info = list(g)
            return byte(head, g.index(addr))
        r = self.res(addr, 1)
        b.stmts.append(S("load", addr, r, [e], space))
        return r

    def store(self, addr, e, v, space="ram"):
        self.b.stmts.append(S("store", addr, None, [e, v], space))

    def space(self, e):
        return "io" if is_c(e) and e.args[0] < 0x100 else "ram"

    def call(self, t, addr, R):
        s = self.summ[t]
        h = s.lib.helper if s.lib else None
        fin = self.fin
        if h:
            ins, outs = h
            vals = [fin(cat([fin(R[r]) for r in g])) for g in ins]
            for r in s.clob:
                R[r] = raw("junk", 1, addr, r)
            for g, o in outs.items():
                v = helper_val(o, vals, len(g))
                for k, r in enumerate(g):
                    R[r] = byte(v, k)
            R[1] = const(0, 1)
            self.C = self.Z = self.T = None
            if s.lib.name in ("__cmpsf2", "__gesf2"):
                self.Z = ("val", v)
            return
        groups = s.params
        args = [fin(cat([fin(R[r]) for r in g])) for g in groups]
        rets = s.rets
        res = raw("res", len(rets), addr) if rets else None
        self.b.stmts.append(S("call", addr, res, args, None, t))
        for r in s.clob:
            R[r] = raw("junk", 1, addr, r)
        for k, r in enumerate(rets):
            R[r] = byte(res, k)
        R[1] = const(0, 1)
        self.C = self.Z = self.T = None

    def step(self, i, R):
        o, a, b = i.op, i.a, i.b
        fin = self.fin
        c1 = lambda v: const(v, 1)

        def logic(v):
            self.Z = ("val", v)

        def rd(r):
            return R[r]
        if o == "ldi":
            R[a] = c1(b)
        elif o == "mov":
            R[a] = R[b]
        elif o == "movw":
            R[a], R[a + 1] = R[b], R[b + 1]
        elif o in ("add", "sub", "subi", "cp", "cpi", "neg"):
            x, y = (c1(0), R[a]) if o == "neg" else (R[a], c1(b) if o in ("subi", "cpi") else R[b])
            ch = Chain("add" if o == "add" else "sub", x, y)
            if o in ("add", "sub", "subi", "neg"):
                R[a] = cref(ch, 0) if not (is_c(x) and is_c(y)) else mk(ch.kind, 1, x, y)
                if o == "sub" and a == b:
                    R[a] = c1(0)
            self.C, self.Z = ("chain", ch), ("chain", ch, True)
        elif o in ("adc", "sbc", "sbci", "cpc"):
            kind = "add" if o == "adc" else "sub"
            x, y = R[a], c1(b) if o == "sbci" else R[b]
            k = self.C
            if k and k[0] == "chain" and k[1].kind == kind:
                ch = k[1]
                if kind == "sub" and all(is_c(fin(z), 0) for z in ch.a):
                    fx, fy = fin(x), fin(y)
                    if is_c(fy, 0) and fx.op == "neg":
                        x, y = c1(0), fx.args[0]
                    elif is_c(fy, 0xFF) and fx.op == "com":
                        x, y = c1(0), fx.args[0]
                ch.a.append(x)
                ch.b.append(y)
                if o != "cpc":
                    R[a] = cref(ch, len(ch.a) - 1)
                self.Z = ("chain", ch, False)
            else:
                c = self.carry()
                if kind == "sub" and fin(x) is fin(y):
                    w = k[1] if k and k[0] == "chain" else None
                    if w and w.kind == "add" and len(w.a) == 1 and fin(w.a[0]) is fin(w.b[0]):
                        s_ = fin(w.a[0])
                        v = byte(mk("sext", 2, s_), 1)
                    elif c.op == "slt" and is_c(c.args[1], 0):
                        v = byte(mk("sext", c.args[0].w + 1, c.args[0]), c.args[0].w)
                    else:
                        v = mk("neg", 1, mk("b2i", 1, c))
                    if o != "cpc":
                        R[a] = v
                    # every further sbc of a register with itself repeats the borrow
                    self.C = ("bool", c)
                    self.Z = ("val", v)
                    return
                v = mk(kind, 1, mk(kind, 1, fin(x), fin(y)), mk("b2i", 1, c))
                if o != "cpc":
                    R[a] = v
                t = mk(kind, 2, mk(kind, 2, zext(fin(x), 2), zext(fin(y), 2)), mk("b2i", 2, c))
                self.C = ("bool", cmp("ne", byte(t, 1), c1(0)))
                self.Z = ("val", v)
        elif o in ("adiw", "sbiw"):
            ch = Chain("add" if o == "adiw" else "sub", R[a], c1(b))
            ch.a.append(R[a + 1])
            ch.b.append(c1(0))
            R[a], R[a + 1] = cref(ch, 0), cref(ch, 1)
            self.C, self.Z = ("chain", ch), ("chain", ch, True)
        elif o in ("inc", "dec"):
            R[a] = mk("add", 1, fin(R[a]), c1(1 if o == "inc" else 255))
            logic(R[a])
        elif o in ("and", "andi", "or", "ori", "eor"):
            x, y = fin(R[a]), c1(b) if o in ("andi", "ori") else fin(R[b])
            if o == "eor" and a == b:
                R[a] = c1(0)
            else:
                R[a] = mk({"and": "and", "andi": "and", "or": "or", "ori": "or", "eor": "xor"}[o], 1, x, y)
            logic(R[a])
        elif o == "com":
            R[a] = mk("com", 1, fin(R[a]))
            logic(R[a])
            self.C = ("bool", raw("const", 0, 1))
        elif o == "swap":
            R[a] = mk("swap", 1, fin(R[a]))
        elif o in ("lsr", "asr"):
            ch = Chain("shr" if o == "lsr" else "sar", R[a], None)
            ch.b = []
            R[a] = cref(ch, 0)
            self.C, self.Z = ("chain", ch), ("chain", ch, False)
        elif o == "ror":
            k = self.C
            if k and k[0] == "chain" and k[1].kind in ("shr", "sar"):
                ch = k[1]
                ch.a.append(R[a])
                R[a] = cref(ch, len(ch.a) - 1)
                self.Z = ("val", R[a])
            else:
                c = self.carry()
                x = fin(R[a])
                R[a] = mk("or", 1, mk("shr", 1, x, c1(1)), mk("shl", 1, mk("b2i", 1, c), c1(7)))
                self.C = ("bool", cmp("ne", mk("and", 1, x, c1(1)), c1(0)))
                self.Z = ("val", R[a])
        elif o in ("mul", "muls", "mulsu"):
            x, y = fin(R[a]), fin(R[b])
            v = mk("mul", 2, mk("sext" if o != "mul" else "zext", 2, x), mk("sext" if o == "muls" else "zext", 2, y))
            R[0], R[1] = byte(v, 0), byte(v, 1)
            self.C, self.Z = ("bool", cmp("slt", v, const(0, 2))), ("val", v)
        elif o in ("lds", "in"):
            if o == "in" and b == SPL or o == "lds" and b == SPL:
                R[a] = byte(mk("add", 2, raw("sp", 2), const(-self.sp, 2)), 0)
            elif b == SPH:
                R[a] = byte(mk("add", 2, raw("sp", 2), const(-self.sp, 2)), 1)
            else:
                R[a] = self.load(i.addr, const(b, 2), "io" if b < 0x100 else "ram")
        elif o in ("sts", "out"):
            if b in (SPL, SPH):
                self.pend[b] = fin(R[a])
                if len(self.pend) == 2:
                    base, off = linear(cat([self.pend[SPL], self.pend[SPH]]))
                    if base is None or base.op != "sp":
                        self.bad = f"stack pointer set to something unusual at {i.addr:#x}"
                    else:
                        self.sp = (-off) & 0xFFFF
                        if self.sp > 0x8000:
                            self.sp -= 0x10000
                    self.pend = {}
            else:
                self.store(i.addr, const(b, 2), R[a], "io" if b < 0x100 else "ram")
        elif o in ("ld", "ldd", "st", "std", "lpm", "elpm", "lpm0"):
            if o == "lpm0":
                a, b = 0, "Z"
            if isinstance(b, tuple):
                r, d, post, pre = {"Y": 28, "Z": 30}[b[0]], b[1], 0, 0
            else:
                r = {"X": 26, "Y": 28, "Z": 30}[b.strip("+-")]
                d, post, pre = 0, int(b[-1] == "+"), int(b[0] == "-")
            p = self.ptr(r)
            if pre:
                p = mk("add", 2, p, const(-1, 2))
                R[r], R[r + 1] = byte(p, 0), byte(p, 1)
            e = mk("add", 2, p, const(d, 2))
            if o in ("st", "std"):
                self.store(i.addr, e, R[a], self.space(e))
            else:
                v = self.load(i.addr, e, "flash" if "lpm" in o else self.space(e))
            if post:
                q = mk("add", 2, p, const(1, 2))
                R[r], R[r + 1] = byte(q, 0), byte(q, 1)
            if o not in ("st", "std"):
                R[a] = v
        elif o == "push":
            v = fin(R[a])
            self.slots[self.sp] = v
            self.sp += 1
            keep = v.op == "init" or a < 18 or a in (28, 29)
            if not keep:
                self.b.stmts.append(S("push", i.addr, None, [v], None, self.sp))
        elif o == "pop":
            self.sp -= 1
            v = self.slots.pop(self.sp, None)
            R[a] = v if v is not None else raw("junk", 1, i.addr, a)
        elif o in ("call", "rcall"):
            if a == i.addr + i.size:
                self.sp += 2
            elif a == 0:
                self.b.stmts.append(S("call", i.addr, None, [], None, 0))
            else:
                self.call(a, i.addr, R)
        elif o == "icall":
            p = self.ptr(30)
            res = raw("res", 2, i.addr)
            args = [fin(cat([R[24], R[25]])), fin(cat([R[22], R[23]])), fin(cat([R[20], R[21]]))]
            self.b.stmts.append(S("icall", i.addr, res, [p, *args]))
            for r in list(range(18, 28)) + [30, 31, 0]:
                R[r] = raw("junk", 1, i.addr, r)
            R[24], R[25], R[1] = byte(res, 0), byte(res, 1), c1(0)
            self.C = self.Z = self.T = None
        elif o in ("bset", "bclr"):
            if a == 7:
                self.b.stmts.append(S("sei" if o == "bset" else "cli", i.addr))
            elif a == 6:
                self.T = raw("const", 0, int(o == "bset"))
            elif a == 0:
                self.C = ("bool", raw("const", 0, int(o == "bset")))
            else:
                raise Unsupported(f"{o} {a} at {i.addr:#x}")
        elif o in ("sbi", "cbi"):
            r = raw("res", 1, i.addr)
            self.b.stmts.append(S("load", i.addr, r, [const(a, 2)], "io"))
            v = mk("or", 1, r, c1(1 << b)) if o == "sbi" else mk("and", 1, r, c1(~(1 << b)))
            self.store(i.addr, const(a, 2), v, "io")
        elif o == "bst":
            self.T = cmp("ne", mk("and", 1, fin(R[a]), c1(1 << b)), c1(0))
        elif o == "bld":
            if self.T is None:
                raise Unsupported("T flag used without a known source")
            R[a] = mk("or", 1, mk("and", 1, fin(R[a]), c1(~(1 << b))), mk("shl", 1, mk("b2i", 1, fin(self.T)), c1(b)))
        elif o in ("nop", "wdr", "sleep"):
            self.b.stmts.append(S(o, i.addr))
        elif o in BRANCHES:
            return self.cond(o, i)
        elif o in ("sbrc", "sbrs"):
            return cmp("eq" if o == "sbrc" else "ne", mk("and", 1, fin(R[a]), c1(1 << b)), c1(0))
        elif o in ("sbic", "sbis"):
            v = self.load(i.addr, const(a, 2), "io")
            return cmp("eq" if o == "sbic" else "ne", mk("and", 1, v, c1(1 << b)), c1(0))
        elif o == "cpse":
            return cmp("eq", fin(R[a]), fin(R[b]))
        elif o in ("jmp", "rjmp", "ret", "reti"):
            pass
        else:
            raise Unsupported(f"instruction {o} at {i.addr:#x}")

    # -- repeat until the picture is stable --------------------------------------------------------------------
    def lift(self):
        for _ in range(60):
            self.build()
            self.run()
            if not self.learn():
                if self.bad:
                    raise Unsupported(self.bad)
                return self
        raise Unsupported("analysis did not settle")

    def learn(self):
        ch = False
        # branches that always go the same way
        for a in self.rpo:
            b = self.blocks[a]
            if b.term[0] == "br" and is_c(b.term[1]):
                self.taken[b.insns[-1].addr] = b.term[2] if b.term[1].args[0] else b.term[3]
                ch = True
            elif b.term[0] == "br" and b.term[2] == b.term[3]:
                self.taken[b.insns[-1].addr] = b.term[2]
                ch = True
        if ch:
            return True
        # phis that merge one value
        for a in self.rpo:
            b = self.blocks[a]
            for g, vals in b.phis.items():
                me = raw("phi", len(g), a, g)
                for i, r in enumerate(g):
                    vs = {byte(v, i) for v in vals.values()} - {byte(me, i)}
                    if len(vs) == 1:
                        v = next(iter(vs))
                        if (a, r) in self.norepl:
                            continue
                        if is_c(v):
                            self.repl[a, r] = ("const", v.args[0])
                            ch = True
                        elif v is self.out[self.idom[a]]["r"][r]:
                            self.repl[a, r] = "idom"
                            ch = True
        if ch:
            return True
        # which registers and loads are used together?
        votes, loads = {}, {}
        seen = set()

        def visit(e):
            if e in seen:
                return
            seen.add(e)
            if e.op == "cat":
                run_votes(e.args)
                if len(e.args) == 2 and is_c(e.args[1]) and e.args[0].op == "phi" and len(e.args[0].args) == 2:
                    a_, (r_,) = e.args[0].args
                    if (a_, r_ + 1) in self.repl and r_ % 2 == 0 and (a_, r_ + 1) not in self.norepl:
                        self.norepl.add((a_, r_ + 1))
                        votes.setdefault(a_, set()).add((r_, r_ + 1))
            for x in e.args:
                if isinstance(x, E):
                    visit(x)

        def run_votes(bs):
            n = len(bs)
            i = 0
            while i < n:
                x = bs[i]
                j = i
                if x.op == "phi" and x.w == 1:
                    while j < n and bs[j].op == "phi" and bs[j].args[0] == x.args[0] and bs[j].args[1] == (x.args[1][0] + j - i,) and bs[j].w == 1:
                        j += 1
                    if j - i > 1:
                        votes.setdefault(x.args[0], set()).add(tuple(range(x.args[1][0], x.args[1][0] + j - i)))
                elif x.op == "byte" and x.args[0].op == "phi" or x.op == "phi":
                    # joining already grouped parts: (r24,r25) and (r26,r27)
                    regs, k = [], i
                    src = lambda q: q.args[0] if q.op == "byte" else q
                    while k < n and src(bs[k]).op == "phi" and src(bs[k]).args[0] == src(x).args[0]:
                        s_ = src(bs[k])
                        regs.append(s_.args[1][bs[k].args[1] if bs[k].op == "byte" else 0])
                        k += 1
                    if len(regs) in (2, 4) and regs == list(range(regs[0], regs[0] + len(regs))):
                        votes.setdefault(src(x).args[0], set()).add(tuple(regs))
                    j = max(k, i + 1)
                elif x.op == "res" and x.w == 1 or x.op == "byte" and x.args[0].op == "res":
                    k, seq = i, []
                    while k < n and (bs[k].op == "res" and bs[k].w == 1):
                        seq.append(bs[k].args[0])
                        k += 1
                    if len(seq) > 1:
                        loads.setdefault(tuple(seq), 0)
                    j = max(k, i + 1)
                i = max(j, i + 1)

        for a in self.rpo:
            b = self.blocks[a]
            for s in b.stmts:
                for x in s.a:
                    if isinstance(x, E):
                        visit(x)
            if b.term[0] in ("br", "sw"):
                visit(b.term[1])
            for g, vals in b.phis.items():
                for v in vals.values():
                    visit(v)
            # single registers whose incoming values are neighbouring bytes of one wide value
            gs = [g for g in b.phis if len(g) == 1]
            for g in gs:
                h = (g[0] + 1,)
                if h in b.phis and g[0] % 2 == 0:
                    for p in b.phis[g]:
                        x, y = b.phis[g][p], b.phis[h][p]
                        if x.op == y.op == "byte" and x.args[0] is y.args[0] and y.args[1] == x.args[1] + 1:
                            votes.setdefault(a, set()).add((g[0], h[0]))
            for g in [g for g in b.phis if len(g) == 2]:
                h = (g[0] + 2, g[0] + 3)
                if h in b.phis and g[0] % 2 == 0:
                    for p in b.phis[g]:
                        x, y = b.phis[g][p], b.phis[h][p]
                        if x.op == "lo" and y.op == "lo" and y.args[0].op == "shr" and y.args[0].args[0] is x.args[0] and is_c(y.args[0].args[1], 16):
                            votes.setdefault(a, set()).add(g + h)
        if self.f.rets and len(self.f.rets) > 1:
            for a in self.rpo:
                if self.blocks[a].term[0] == "ret":
                    visit(cat([self.out[a]["r"][r] for r in self.f.rets]))
        # an argument put on the stack and fetched as one number is one number
        Y = lambda i, o: i.op == o and isinstance(i.b, tuple) and i.b[0] == "Y"
        at = {}
        for i in self.blocks[self.f.entry].insns:
            if Y(i, "std") and i.a in ARGS:
                at.setdefault(i.b[1], i.a)
        for b in self.blocks.values() if at else ():
            for q in zip(*(b.insns[k:] for k in range(4))):
                if all(Y(i, "ldd") and i.a == q[0].a + k and i.b[1] == q[0].b[1] + k for k, i in enumerate(q)):
                    g = tuple(at.get(i.b[1]) for i in q)
                    if g[0] is not None and g[0] % 2 == 0 and g == tuple(range(g[0], g[0] + 4)) and set(g) <= self.livein[self.f.entry]:
                        votes.setdefault(self.f.entry, set()).add(g)
        for blk, gs in votes.items():
            have = self.groups.setdefault(blk, [])
            for g in gs:
                if len(g) in (2, 4) and g not in have:
                    if len(g) == 4 and any(set(g) & set(h) and not set(h) <= set(g) for h in have):
                        continue
                    if any(set(g) & set(h) and len(h) == len(g) for h in have):
                        continue
                    if any(set(g) < set(h) for h in have):
                        continue
                    have.append(g)
                    ch = True
        # loads next to each other in memory and in the code
        for seq in loads:
            if len(seq) not in (2, 4) or any(q in g for q in seq for g in self.lgroups.values()):
                continue
            b = next((b for b in self.blocks.values() if any(s.addr == seq[0] and s.kind == "load" for s in b.stmts)), None)
            if b is None:
                continue
            idx = {s.addr: k for k, s in enumerate(b.stmts) if s.kind == "load"}
            if not all(q in idx for q in seq):
                continue
            st = [b.stmts[idx[q]] for q in seq]
            base, off = linear(st[0].a[0])
            if not all(linear(s.a[0]) == (base, off + k & 0xFFFF) for k, s in enumerate(st)):
                continue
            if st[0].space == "io" and off not in IO16:
                continue
            lo, hi = min(idx[q] for q in seq), max(idx[q] for q in seq)
            if any(s.kind not in ("load",) for s in b.stmts[lo:hi + 1]):
                continue
            if b.stmts[lo].addr != min(seq):
                continue
            self.lgroups[seq[0]] = seq
            for q in seq[1:]:
                self.lgroups[q] = seq
            ch = True
        return ch


def helper_val(o, v, w):
    if o in ("mul", "udiv", "umod", "sdiv", "smod"):
        return mk(o, w, *v)
    if o == "neg":
        return mk("neg", w, v[0])
    if o == "mul10":
        return mk("mul", w, v[0], const(10, w))
    if o.startswith("mul_"):
        z = {"u": lambda x: zext(x, 4), "s": lambda x: mk("sext", 4, x), "4": lambda x: x}
        a, b = o[4], o[5]
        a = {"o": lambda x: raw("cat", 4, byte(x, 0), byte(x, 1), const(255, 1), const(255, 1))}.get(a) or z[a]
        return mk("mul", 4, a(v[0]), z[b](v[1]))
    return raw(o, w, *v)


class Summary:
    def __init__(self):
        self.args, self.clob, self.rets, self.params, self.lib, self.noret = set(), set(), (), [], None, False


def summarise(prog):
    """Registers each function reads, destroys and returns, found from the machine code alone."""
    summ = {e: Summary() for e in prog.funcs}
    keep = set(range(2, 18)) | {28, 29}      # only these are put back before a function returns
    for e, f in prog.funcs.items():
        summ[e].lib = f.lib
    ch = True
    while ch:
        ch = False
        for e, f in prog.funcs.items():
            s = summ[e]
            cl, saved = set(), set()
            for i in f.insns.values():
                if i.op == "push":
                    saved.add(i.a)
                    continue
                if i.op == "pop":
                    continue
                if i.op in ("call", "rcall") and i.a in summ:
                    cl |= summ[i.a].clob
                elif i.op == "icall":
                    cl |= set(range(18, 28)) | {0, 1, 30, 31}
                else:
                    cl |= rw(i)[1]
            for t in f.tails:
                if t in summ:
                    cl |= summ[t].clob
            pops = {i.a for i in f.insns.values() if i.op == "pop"}
            cl |= {r for r in pops if r not in saved}
            cl -= saved & pops & keep
            if f.lib and f.lib.name in ASM:     # ready-made code from the C library: the compiler assumes the worst
                cl = cl - keep | {0, *range(18, 28), 30, 31}
            if cl != s.clob:
                s.clob = cl
                ch = True
    return summ


def user_funcs(prog):
    """Functions to turn into source: reachable from main and the handlers without passing through the library."""
    todo, seen = [prog.main, *prog.ctors, *prog.vecs.values(), *prog.vtables.values()], {}
    while todo:
        e = todo.pop()
        f = prog.funcs[e]
        if e in seen or f.lib:
            continue
        seen[e] = f
        todo += [*f.calls, *f.tails]
    return seen


def live_regs(prog, summ):
    """Interprocedural liveness: argument registers in, result registers out."""
    funcs = prog.funcs
    lifters = {}
    user = user_funcs(prog)
    for e, f in funcs.items():
        s = summ[e]
        if f.lib:
            m = f.lib
            if m.helper:
                s.args = {r for g in m.helper[0] for r in g}
            else:
                s.params = [tuple(p["r"]) for p in m.params if "r" in p and all(8 <= r <= 25 for r in p["r"])]
                s.args = {r for g in s.params for r in g}
                w = m.ret[1] or 0
                s.maxret = {0: (), 1: (24,), 2: (24, 25), 4: (22, 23, 24, 25), 6: (), 8: ()}.get(w, ())
                if m.sig.get("params") is None:
                    asm_abi(m, s)
    rounds = 0
    while True:
        rounds += 1
        ch = False
        for e, f in funcs.items():
            s = summ[e]
            if e not in user:
                continue
            lf = Lifter(prog, f, summ)
            lf.build()
            lifters[e] = lf
            if True:
                a = {r for r in lf.livein[e] if r in ARGS}
                if f.isr or e == prog.main or e in prog.ctors:
                    a = set()
                if a != s.args:
                    s.args = a
                    ch = True
        # results: registers a caller reads after the call before writing them
        want = {e: set() for e in funcs}
        for e, lf in lifters.items():
            for b in lf.blocks.values():
                live = set()
                for t in b.succ:
                    live |= lf.livein[t]
                if b.end == "ret":
                    live |= set(funcs[e].rets)
                if b.end in ("tail", "fall"):
                    t = b.insns[-1].a if b.end == "tail" else b.insns[-1].addr + b.insns[-1].size
                    if t in want:
                        want[t] |= set(funcs[e].rets)
                        live = set(summ[t].args)
                for i in reversed(b.insns):
                    if i.op in ("call", "rcall") and i.a in summ:
                        want[i.a] |= live & summ[i.a].clob
                        live = live - summ[i.a].clob - {1} | set(summ[i.a].args)
                    elif i.op == "push" and (i.a < 18 or i.a in (28, 29)):
                        pass
                    else:
                        r, w = rw(i, prog)
                        if i.op == "icall":
                            w = set(range(18, 28)) | {30, 31, 0, 1}
                        live = live - w | r
        for e, f in funcs.items():
            w = {r for r in want[e] if 18 <= r <= 25}
            r = (18, 19, 20, 21, 22, 23, 24, 25) if w & {18, 19, 20, 21} else (22, 23, 24, 25) if w & {22, 23} else (24, 25) if 25 in w else (24,) if 24 in w else ()
            if f.lib and not f.lib.helper:
                m = summ[e].maxret
                r = m if r and m else ()
            if f.isr or e == prog.main:
                r = ()
            if e in prog.vtables.values() and not f.lib:
                r = (24, 25)                # size_t write(uint8_t), whoever calls it
            if r != summ[e].rets:
                summ[e].rets = f.rets = r
                ch = True
        if not ch:
            return lifters
        if rounds > 40:
            raise Unsupported("register use did not settle")


ASM = {"countPulseASM": ([(24, 25), (22,), (20,), (16, 17, 18, 19)], (22, 23, 24, 25)), "eeprom_read_byte": ([(24, 25)], (24,)), "eeprom_write_byte": ([(24, 25), (22,)], ()), "strlen": ([(24, 25)], (24, 25)),
       "strcmp": ([(24, 25), (22, 23)], (24, 25)), "strcpy": ([(24, 25), (22, 23)], (24, 25)), "strchr": ([(24, 25), (22, 23)], (24, 25)),
       "strstr": ([(24, 25), (22, 23)], (24, 25)), "strncmp": ([(24, 25), (22, 23), (20, 21)], (24, 25)), "strncpy": ([(24, 25), (22, 23), (20, 21)], (24, 25)),
       "memcpy": ([(24, 25), (22, 23), (20, 21)], (24, 25)), "memset": ([(24, 25), (22,), (20, 21)], (24, 25)), "memmove": ([(24, 25), (22, 23), (20, 21)], (24, 25)),
       "atoi": ([(24, 25)], (24, 25)), "atol": ([(24, 25)], (22, 23, 24, 25)), "itoa": ([(24, 25), (22, 23), (20, 21)], (24, 25)),
       "__itoa_ncheck": ([(24, 25), (22, 23), (20,)], (24, 25)), "__utoa_ncheck": ([(24, 25), (22, 23), (20,)], (24, 25)),
       "__ltoa_ncheck": ([(22, 23, 24, 25), (20, 21), (18,)], (24, 25)), "__ultoa_ncheck": ([(22, 23, 24, 25), (20, 21), (18,)], (24, 25)),
       "random": ([], (22, 23, 24, 25)), "srandom": ([(22, 23, 24, 25)], ()), "abort": ([], ()), "malloc": ([(24, 25)], (24, 25)), "free": ([(24, 25)], ()), "realloc": ([(24, 25), (22, 23)], (24, 25)),
       "dtostrf": ([(22, 23, 24, 25), (20,), (18,), (16, 17)], (24, 25)), "atof": ([(24, 25)], (22, 23, 24, 25)),
       **{n: ([W], W) for n in ("sin", "cos", "sqrt", "log", "exp", "floor", "atan", "square", "ceil", "fabs", "round", "trunc", "log10", "tan", "asin", "acos") for W in [(22, 23, 24, 25)]},
       **{n: ([(22, 23, 24, 25), (18, 19, 20, 21)], (22, 23, 24, 25)) for n in ("pow", "atan2", "fmod")},
       **{n: ([(24, 25)], (24, 25)) for n in ("isdigit", "isalpha", "isspace", "isupper", "islower", "ispunct", "isgraph", "isalnum", "isprint", "iscntrl", "isxdigit", "toupper", "tolower", "isblank")},
       }
FLOATF = {n for n, (a, r) in ASM.items() if r == (22, 23, 24, 25) and n not in ("atol", "random")}


def asm_abi(m, s):
    k = ASM.get(m.name)
    if k:
        s.params, s.maxret = list(k[0]), k[1]
        s.args = {r for g in s.params for r in g}
        m.asm = True
