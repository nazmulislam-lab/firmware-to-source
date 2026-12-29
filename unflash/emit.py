"""Write lifted functions out as an Arduino sketch.

Values are printed only where a variable, a global or a still-valid subexpression really holds them: while walking the
code we track what each variable contains, and whenever a value would no longer be available we give it its own variable.
"""
import math
import re
import struct

from . import api
from .chip import REG16, REG8, pin_of
from .expr import E, byte, cat, const, is_c, linear, mask, mk, raw, sval
from .match import HELPERS, PIN_TABLES, PORT_TABLES
from .program import Unsupported
from .structure import Graph, ends, structure, succs

SER_SIZE = 0x9D
CT = {("u", 1): "byte", ("s", 1): "char", ("u", 2): "unsigned int", ("s", 2): "int", ("u", 4): "unsigned long", ("s", 4): "long", ("f", 4): "float"}
RAWT = {("u", 1): "uint8_t", ("s", 1): "int8_t", ("u", 2): "uint16_t", ("s", 2): "int16_t", ("u", 4): "uint32_t", ("s", 4): "int32_t", ("f", 4): "float"}
FOPS = {"fadd": "+", "fsub": "-", "fmul": "*", "fdiv": "/"}


def uf_find(d, x):
    while d.setdefault(x, x) != x:
        d[x] = d[d[x]]
        x = d[x]
    return x


class Out:
    """A printed expression: text, precedence, C width after promotion, exactness ('U' unsigned value, 'S' signed value)."""
    __slots__ = ("t", "p", "cw", "ex", "uns")

    def __init__(self, t, p, cw, ex, uns=False):
        self.t, self.p, self.cw, self.ex, self.uns = t, p, cw, ex, uns


def par(o, p):
    return f"({o.t})" if o.p < p else o.t


# precedence: higher binds tighter
PREC = {"*": 13, "/": 13, "%": 13, "+": 12, "-": 12, "<<": 11, ">>": 11, "<": 10, ">": 10, "<=": 10, ">=": 10, "==": 9, "!=": 9, "&": 8, "^": 7, "|": 6, "&&": 5, "||": 4, "?": 3}


class Program:
    """Everything shared by the functions of one sketch: globals, strings, tables and types."""

    def __init__(self, prog, summ, lifters, flat_ram=False):
        self.p, self.summ, self.l = prog, summ, lifters
        self.flat = flat_ram
        self.uf, self.votes = {}, {}
        self.syms = {n: a for (k, n), a in prog.syms.items() if k == "D"}
        self.serial = self.syms.get("Serial")
        self.ptrcells = set()
        self.helpers = set()
        self.fnames = {}
        self.devices, self.device_at = {}, {}      # printing objects by virtual table: name, and where they live
        self.flash = {}
        self.fbases = {split_addr(s.a[0])[0] for lf in lifters.values() for b in lf.blocks.values() for s in b.stmts if s.kind == "load" and s.space == "flash"} - {None}
        self.reaches, self.reach, self.extent, self.steps = [], {}, {}, set()    # how far past an address code looks
        self.gacc = {}      # address -> set of widths used directly
        self.gidx = {}      # base address -> set of (width, scale)
        self.gstr = {}      # address passed as text
        self.isrvars, self.isrreads = set(), set()
        self.objs = {}      # address -> class name ("String")
        for e in lifters:
            f = prog.funcs[e]
            self.fnames[e] = f.isr or ("loop_main" if e == prog.main else None)
        k = 1
        for e in sorted(lifters):
            if self.fnames[e] is None:
                n = prog.funcs[e].name
                m = re.match(r"_ZN?K?(?:\d+[A-Za-z]+)*?(\d+)", n or "")
                self.fnames[e] = f"function{k}" if not n or n.startswith("_") else f"{n}_copy"
                k += 1

    # -- types ----------------------------------------------------------------------------------------------------
    def target(self, s):
        """The object a print statement goes to; None is Serial."""
        if s.dev is not None:
            return s.dev
        lib = self.summ[s.info].lib
        v = next((v for v, p in zip(s.a, (p for p in lib.params if "r" in p)) if p["n"] == "this"), None)
        if v is None:
            a = getattr(lib, "binds", {}).get(("D", "Serial"))
            v = None if a is None else const(a, 2)
        return None if v is None or is_c(v) and v.args[0] == self.serial else v

    def device(self, v):
        """The printing object at an address: the one whose first two bytes point at that virtual table."""
        if not self.p.vtables:
            return None
        if not self.device_at:
            mem = dict(self.p.ram_init)
            for l in self.l.values():
                for b in l.blocks.values():
                    for s in b.stmts:
                        if s.kind == "store" and s.space == "ram" and is_c(s.a[0]) and is_c(s.a[1]):
                            for k in range(s.a[1].w):
                                mem[s.a[0].args[0] + k] = s.a[1].args[0] >> 8 * k & 255
            for a in list(mem):
                t = mem[a] | mem.get(a + 1, 0) << 8
                if t in self.p.vtables:
                    self.device_at.setdefault(t, []).append(a)
        for t, at in self.device_at.items():
            if (is_c(v) and v.args[0] in at) or (not is_c(v) and len(self.device_at) == 1 and len(at) == 1):
                return self.devices.setdefault(t, f"device{len(self.devices) + 1}")
        return None

    def cell(self, c):
        return uf_find(self.uf, c)

    def join(self, a, b):
        a, b = self.cell(a), self.cell(b)
        if a != b:
            self.uf[a] = b
            va, vb = self.votes.pop(a, None), self.votes.setdefault(b, {})
            for k, v in (va or {}).items():
                vb[k] = vb.get(k, 0) + v

    def vote(self, c, k, n=1):
        v = self.votes.setdefault(self.cell(c), {})
        v[k] = v.get(k, 0) + n

    def sign(self, c, w):
        v = self.votes.get(self.cell(c), {})
        if w == 4 and v.get("f", 0) > v.get("i", 0):
            return "f"
        if w == 1:
            return "s" if v.get("s", 0) > v.get("u", 0) else "u"
        return "u" if v.get("u", 0) > v.get("s", 0) or w == 4 and v.get("u", 0) and v.get("u", 0) == v.get("s", 0) else "s"

    # -- globals --------------------------------------------------------------------------------------------------
    def lib_region(self, a):
        if self.serial is not None and self.serial <= a < self.serial + SER_SIZE:
            return "((volatile uint8_t *)&Serial)", self.serial, SER_SIZE
        for n, w in (("timer0_millis", 4), ("timer0_overflow_count", 4)):
            if n in self.syms and self.syms[n] <= a < self.syms[n] + w:
                self.helpers.add(n)
                return f"((volatile uint8_t *)&{n})", self.syms[n], w
        return None

    def in_ram(self, a):
        return 0x100 <= a < self.p.ram_end

    def layout(self):
        """Split the user's RAM into variables and arrays."""
        P = self.p
        starts = {}
        libs = []
        if self.serial is not None:
            libs.append((self.serial, self.serial + SER_SIZE))
        for n, w in (("timer0_millis", 4), ("timer0_overflow_count", 4), ("timer0_fract", 1), ("vtable for HardwareSerial", 18), ("_ZTV14HardwareSerial", 18)):
            if n in self.syms:
                libs.append((self.syms[n], self.syms[n] + w))
        libs.sort()
        islib = lambda a: any(l <= a < h for l, h in libs)
        for a, ws in self.gacc.items():
            if self.in_ram(a) and not islib(a):
                starts.setdefault(a, [0, None])
                starts[a][0] = max(starts[a][0], max(ws))
        for a, ks in self.gidx.items():
            if self.in_ram(a) and not islib(a):
                starts.setdefault(a, [0, None])[1] = max([k[0] for k in ks] + [x for x in [min(k[2] for k in ks)] if x in (2, 4)])
        for a in self.gstr:
            if self.in_ram(a) and not islib(a):
                starts.setdefault(a, [0, None])
                if starts[a][1] is None:
                    starts[a][1] = 1
        for a, c in self.objs.items():
            if self.in_ram(a) and not islib(a):
                starts[a] = [6, None, c]
        self.vars = []
        need = {}
        for a, n in self.extent.items():        # an object handed to a function: everything the function looks at stays together
            if islib(a) or n < 2 or len(starts.get(a, ())) > 2:
                continue
            e = a + n
            if n == ALL:
                e = a + 1
                for k in sorted(k for k in starts if k > a):
                    if len(starts[k]) > 2 or islib(k) or k > e + 8 or self.const_text(k) or (a < P.data[1]) != (k < P.data[1]):
                        break
                    e = k + max(starts[k][0], 1)
            if any(a < k < e for k in starts):
                need[a] = min(e, P.ram_end)
                starts.setdefault(a, [0, 1])
        keys = sorted(starts)
        end_of = lambda a: min([x for x in keys if x > a] + [l for l, h in libs if l > a] + [P.ram_end] + ([P.data[1]] if a < P.data[1] else []))
        i = 0
        while i < len(keys):
            a = keys[i]
            st = starts[a]
            w, el = st[0], st[1]
            if len(st) > 2:
                self.vars.append([a, a + 6, "obj", 6, None, st[2]])
                i += 1
                while i < len(keys) and keys[i] < a + 6:
                    i += 1
                continue
            if el is None:
                e = a + w
            else:
                e = max(end_of(a), a + max(w, el))
                if a in self.gstr and el == 1 and self.const_text(a) and not self.written_at(a):      # text runs to its end, whatever points into it
                    while P.ram_init.get(e - 1):
                        e += 1
            if a in need:
                e = max(e, need[a])
                if el is None:
                    el = 1
            i += 1
            if el is None and w > 1 and any((a, x) in self.stores for x in self.gacc.get(a, ()) if x < w):
                el = 1
            wide = lambda b: min((k[2] for k in self.gidx.get(b, ())), default=0)
            while i < len(keys) and (keys[i] < e or el and keys[i] - a < wide(keys[i])):      # overlapping uses: one array of bytes
                b = keys[i]
                if el is None and starts[b][1] is None and b + starts[b][0] <= e and not any((b, x) in self.stores for x in self.gacc[b]):
                    i += 1      # only a part of the variable is looked at
                    continue
                e = max(e, b + max(starts[b][0], 1))
                if starts[b][1]:
                    e = max(e, end_of(b))
                el = 1 if el is None or starts[b][1] not in (None, el) or starts[b][0] > el or (b - a) % el else el
                i += 1
            if el and (e - a) % el:
                el = 1
            self.vars.append([a, e, "array" if el else "var", el or w, None, None])
        na = nv = ns = 0
        for v in self.vars:
            if v[2] == "obj":
                ns += 1
                v[4] = f"text{ns}"
            elif v[2] == "array":
                na += 1
                v[4] = f"array{na}"
            else:
                nv += 1
                v[4] = f"var{nv}"

    def find(self, a):
        for v in self.vars:
            if v[0] <= a < v[1]:
                return v
        return None

    def const_text(self, a):
        """Text at a RAM address that is never written: a string literal."""
        P = self.p
        s = []
        if a not in P.ram_init:
            return None
        while a in P.ram_init and P.ram_init[a]:
            c = P.ram_init[a]
            if not (32 <= c < 127 or c in (9, 10, 13)):
                return None
            s.append(c)
            a += 1
        if a not in P.ram_init:
            return None
        return quote(bytes(s))

    def written(self, a, n):
        return any(a <= x < a + n or x <= a < x + w for x, w in self.stores) or any(x <= a + n for x in self.istores if x >= 0x100 and self.same_block(x, a))

    def written_at(self, a):
        return a in self.istores or any(x <= a < x + w for x, w in self.stores)

    def same_block(self, x, a):
        v = self.find(x)
        return v is not None and v[0] <= a < v[1]

    # -- flash tables -----------------------------------------------------------------------------------------------
    def table(self, a):
        for n, t in {**PIN_TABLES, **PORT_TABLES}.items():      # the core has these too
            b = self.p.syms.get(("F", n))
            if b is not None and b <= a < b + len(t):
                return n if a == b else f"((const uint8_t *){n} + {a - b})"
        b = max([x for x in self.fbases if a - 4 < x <= a], default=a)
        while any(b - 4 < x < b for x in self.fbases):
            b = min(x for x in self.fbases if b - 4 < x < b)
        self.flash.setdefault(b, None)
        return f"table_{b:x}" if a == b else f"(table_{b:x} + {a - b})"


def quote(b):
    m = {10: "\\n", 13: "\\r", 9: "\\t", 34: '\\"', 92: "\\\\"}
    return '"' + "".join(m.get(c, chr(c)) for c in b) + '"'


def charlit(v):
    if 32 <= v < 127 and v not in (39, 92):
        return f"'{chr(v)}'"
    return {10: "'\\n'", 13: "'\\r'", 9: "'\\t'", 39: "'\\''", 92: "'\\\\'"}.get(v)


class Fn:
    """Printer for one function."""

    def __init__(self, G, e):
        self.G, self.e, self.l = G, e, G.l[e]
        self.f = G.p.funcs[e]
        self.B = self.l.blocks
        self.order = self.l.rpo
        self.defs = {}
        self.where = {}
        for a in self.order:
            for k, s in enumerate(self.B[a].stmts):
                if s.res is not None:
                    self.defs[s.res] = s
                    self.where[s.res] = (a, k)
        lets = {r for r, s in self.defs.items() if s.kind == "let"}
        self.uf = {}
        self.rename = {}
        self.dead_phis()
        self.temps, self.resc = lets, set()
        self.frame = self.frame_info()
        self.defx = {}
        self._loops = None

    # -- phi classes ------------------------------------------------------------------------------------------------
    def dead_phis(self):
        """Which phis matter: those that reach a statement, a branch or a result."""
        live, todo = set(), []
        for a in self.order:
            b = self.B[a]
            for s in b.stmts:
                for x in s.a:
                    if isinstance(x, E):
                        todo += x.deps
            if b.term[0] in ("br", "sw"):
                todo += b.term[1].deps
            if b.term[0] == "ret" and self.f.rets:
                todo += self.retval(a).deps
        args = {}
        for a in self.order:
            for g, vals in self.B[a].phis.items():
                args[raw("phi", len(g), a, g)] = vals
        while todo:
            x = todo.pop()
            if x in live:
                continue
            live.add(x)
            if x in args:
                for v in args[x].values():
                    todo += v.deps
        self.livephi = {p for p in args if p in live}
        self.used = live
        self.args = args
        for p in self.livephi:
            for v in args[p].values():
                if v.op == "phi" and v.w == p.w and v in self.livephi and v.args[1] == p.args[1]:
                    self.uf[uf_find(self.uf, p)] = uf_find(self.uf, v)
                elif v.op == "phi" and len(v.args) > 2 and v.w == p.w and v.args[1] == p.args[1]:
                    self.uf[uf_find(self.uf, p)] = uf_find(self.uf, v)

    def cls(self, p):
        return uf_find(self.uf, p)

    def retval(self, a):
        R = self.l.out[a]["r"]
        return cat([R[r] for r in self.f.rets])

    def frame_info(self):
        """Stack space used for local arrays."""
        depth = max((o["sp"] for o in self.l.out.values()), default=0)
        off = []
        self.fr_acc = {}
        for a in self.order:
            for s in self.B[a].stmts:
                for x in s.a:
                    if isinstance(x, E):
                        for y in walk(x):
                            if y.op == "add" and y.args[0].op == "sp" and is_c(y.args[1]):
                                off.append(sval(y.args[1]))
        for a in self.order:
            for sp in (self.l.out[a]["sp"],):
                depth = max(depth, sp)
        if not off:
            return None
        lo = min(off)
        return {"depth": max(depth, -lo), "size": max(depth, -lo) + 8}

    # -- types --------------------------------------------------------------------------------------------------------
    def ncell(self, e):
        if e.op == "phi":
            return ("v", self.e, self.cls(e))
        if e.op == "res":
            return ("t", self.e, e)
        return None

    def gcell(self, addr, w):
        if is_c(addr) and addr.args[0] >= 0x100:
            return ("g", addr.args[0], w)
        base, terms = split_addr(addr)
        if len(terms) == 1 and terms[0].op == "sp":
            return ("sl", self.e, base or 0, w)
        if base is not None and self.G.in_ram(base) and terms:
            return ("ga", base, w)
        return None

    def types(self):
        G = self.G
        for p in self.livephi:
            for v in self.args[p].values():
                c = self.ncell(v)
                if c and v.w == p.w:
                    G.join(self.ncell(p), c)
                self.tvisit(v)
        for a in self.order:
            b = self.B[a]
            for s in b.stmts:
                if s.kind == "load" and s.space != "io" and s.res not in self.used:
                    continue
                for x in s.a:
                    if isinstance(x, E):
                        self.tvisit(x)
                if s.kind == "load" and s.space == "ram":
                    c = self.gcell(s.a[0], s.res.w)
                    if c:
                        G.join(self.ncell(s.res), c)
                    self.addr_use(s.a[0], s.res.w, False)
                elif s.kind == "store":
                    if s.space == "ram":
                        c = self.gcell(s.a[0], s.a[1].w)
                        v = self.ncell(s.a[1])
                        if c and v:
                            G.join(c, v)
                        if c and is_float(s.a[1]):
                            G.vote(c, "f", 3)
                        self.addr_use(s.a[0], s.a[1].w, True)
                elif s.kind == "call":
                    self.call_types(s)
                elif s.kind == "let":
                    v = s.a[0]
                    G.vote(self.ncell(s.res), "f" if is_float(v) else "u" if v.op in ("udiv", "umod", "shr", "zext", "and", "cat") else "s", 3 if is_float(v) else 1)
                if s.kind == "load" and s.space == "io" and s.res.w == 1:
                    G.vote(self.ncell(s.res), "u")
            if b.term[0] in ("br", "sw"):
                self.tvisit(b.term[1])
            if b.term[0] == "ret" and self.f.rets:
                v = self.retval(a)
                self.tvisit(v)
                c = self.ncell(v)
                if c:
                    G.join(c, ("r", self.e))
                if is_float(v):
                    G.vote(("r", self.e), "f", 3)
        for p, vals in self.args.items():
            if p in self.livephi and any(is_float(v) for v in vals.values()):
                G.vote(self.ncell(p), "f", 3)
        for g in self.l.params:
            G.join(("p", self.e, g), ("v", self.e, self.cls(raw("phi", len(g), self.e, g, "param"))))

    def tvisit(self, e, seen=None):
        G = self.G
        for x in walk(e):
            k = None
            if x.op in ("slt", "sge", "sdiv", "smod", "sar", "sext", "sfill", "i2f"):
                k = "s"
            elif x.op in ("ult", "uge", "udiv", "umod", "shr", "zext", "u2f"):
                k = "u"
            elif x.op in ("fadd", "fsub", "fmul", "fdiv", "fcmp", "fcmpg", "funord", "f2i", "f2u"):
                k = "f"
            if k:
                for y in x.args:
                    if isinstance(y, E):
                        self.push_vote(y, k)

    def push_vote(self, y, k):
        c = self.ncell(y)
        if c:
            self.G.vote(c, k, 3 if k == "f" else 1)
        elif y.op in ("add", "sub", "mul", "neg") and k in "su":
            for z in y.args:
                if isinstance(z, E):
                    self.push_vote(z, k)
        elif y.op == "xor" and k == "f":
            self.push_vote(y.args[0], k)

    def addr_use(self, a, w, st):
        G = self.G
        base, terms = split_addr(a)
        if base is not None and not terms:
            if base >= 0x100:
                G.gacc.setdefault(base, set()).add(w)
                if self.isr_side and not st:
                    G.isrreads.add(base)
                if st:
                    G.stores.add((base, w))
                    if self.isr_side:
                        G.isrvars.add(base)
        elif base is not None and G.in_ram(base):
            idx = terms[0]
            for t in terms[1:]:
                idx = mk("add", 2, idx, t)
            G.gidx.setdefault(base, set()).add((w, step_of(idx), step_of(idx, 1024)))
            if st:
                G.istores.add(base)
            if self.isr_side:
                (G.isrvars if st else G.isrreads).add(base)
        else:
            for t in ptr_terms(terms):
                c = self.ncell(t)
                if c:
                    G.ptrcells.add(c)
                    if (base or 0) < 256:
                        G.reaches.append((c, (base or 0) + w))

    def call_types(self, s):
        G = self.G
        t = s.info
        if t == 0:
            return
        lib = G.summ[t].lib
        if not lib:
            for g, v in zip(G.summ[t].params, s.a):
                c = self.ncell(v)
                if c:
                    G.join(c, ("p", t, g))
                if is_float(v):
                    G.vote(("p", t, g), "f", 3)
            if s.res is not None:
                G.join(self.ncell(s.res), ("r", t))
            return
        ps = [p for p in lib.params if "r" in p] if not getattr(lib, "asm", 0) else libc_params(lib.name)
        for p, v in zip(ps, s.a):
            ty = p["t"]
            c = self.ncell(v)
            if ty in ("double", "float") and c:
                G.vote(c, "f", 5)
            elif ty.endswith("*"):
                if c:
                    G.ptrcells.add(c)
                base, terms = split_addr(v)
                if base is not None and G.in_ram(base):
                    if ty in ("String*", "StringSumHelper*"):
                        if not terms:
                            G.objs[base] = "String"
                    elif ty == "Print*" or ty.startswith("__Flash"):
                        pass
                    else:
                        G.gstr.setdefault(base, 0)
                        if lib.name in api.LIBC and api.WRITES.get(lib.name, 9) != ps.index(p):
                            pass
                        elif not ("const" in ty or lib.name in api.API and ":str" in api.API[lib.name]):
                            G.istores.add(base)
            elif c:
                G.vote(c, "u" if "unsigned" in ty else "s", 2)
        for p in lib.params:
            if p.get("t") in ("String*", "StringSumHelper*") and p.get("s") is None and "c" in p:
                G.objs[p["c"] & 0xFFFF] = "String"
        if s.res is not None:
            ty = lib.ret[0] if not getattr(lib, "asm", 0) else {"float": "float", "ptr": "p*", "uint": "unsigned", "ulong": "unsigned"}.get(api.LIBC[lib.name][1], "int")
            G.vote(self.ncell(s.res), "f" if ty in ("float", "double") else "u" if "unsigned" in ty or ty.endswith("*") else "s", 5 if ty in ("float", "double") else 2)

    def ptr_flow(self):
        """Spread the 'this is an address' mark through copies. Returns True when something new was marked."""
        G, ch = self.G, False
        cells = {G.cell(c) for c in G.ptrcells}

        def flows(v, to):
            """v is kept somewhere that holds addresses."""
            ch = False
            base, terms = split_addr(v)
            r = G.reach.get(G.cell(to), 0)
            if base is not None and v.op == "const" and G.in_ram(base):
                if r > G.extent.get(base, 0):
                    G.extent[base] = r
                    ch = True
            elif (base or 0) < 256 and len(terms) == 1 and self.ncell(terms[0]):
                c, k = G.cell(self.ncell(terms[0])), base or 0
                if c == G.cell(to):
                    if k and c not in G.steps:
                        G.steps.add(c)
                        ch = True
                else:
                    n = ALL if r and (r == ALL or k and G.cell(to) in G.steps) else k + r if r else 0
                    if n > G.reach.get(c, 0) and (n < 1024 or n == ALL):
                        G.reach[c] = n
                        ch = True
            if base is not None and G.in_ram(base) and v.op == "const" and base not in G.gidx and base not in G.gstr:
                G.gstr[base] = 0
                ch = True
            for t in ptr_terms(terms):
                c = self.ncell(t)
                if c and G.cell(c) not in cells:
                    G.ptrcells.add(c)
                    cells.add(G.cell(c))
                    ch = True
            return ch
        for p in self.livephi:
            if G.cell(self.ncell(p)) in cells:
                for v in self.args[p].values():
                    ch |= flows(v, self.ncell(p))
        for a in self.order:
            for s in self.B[a].stmts:
                if s.kind == "call" and s.info and not G.summ[s.info].lib:
                    for g, v in zip(G.summ[s.info].params, s.a):
                        if len(g) == 2 and G.cell(("p", s.info, g)) in cells:
                            ch |= flows(v, ("p", s.info, g))
                elif s.kind == "let" and G.cell(self.ncell(s.res)) in cells:
                    ch |= flows(s.a[0], self.ncell(s.res))
                elif s.kind in ("load", "store") and s.space == "ram":
                    v = s.res if s.kind == "load" else s.a[1]
                    c = self.gcell(s.a[0], v.w) if v.w == 2 else None
                    if c and G.cell(c) in cells:
                        if s.kind == "store":
                            ch |= flows(v, c)
                        # addresses that the variable or table holds from the start
                        x, n = c[1] if c[0] != "sl" else -1, 0
                        while x + 1 in G.p.ram_init and (n == 0 or c[0] == "ga"):
                            q = G.p.ram_init[x] | G.p.ram_init[x + 1] << 8
                            if not G.in_ram(q):
                                break
                            if q not in G.gidx and q not in G.gstr:
                                G.gstr[q] = 0
                                ch = True
                            x, n = x + 2, n + 1
        return ch

    # -- printing expressions -----------------------------------------------------------------------------------------
    def name(self, p):
        c = self.cls(p)
        if c not in self.rename:
            if any(len(q.args) > 2 for q in self.members(c)):
                q = next(q for q in self.members(c) if len(q.args) > 2)
                k = self.l.params.index(q.args[1]) if q.args[1] in self.l.params else 0
                self.rename[c] = "arg%d" % (len(self.l.params) - k)
            else:
                self.rename[c] = "v%d" % (sum(1 for n in self.rename.values() if n[0] == "v") + 1)
        return self.rename[c]

    def members(self, c):
        ps = set(self.livephi) | {raw("phi", len(g), self.e, g, "param") for g in self.l.params}
        return [q for q in ps if self.cls(q) == c]

    def tname(self, r):
        k = ("t", r)
        if k not in self.rename:
            self.rename[k] = "t%d" % (sum(1 for n in self.rename.values() if n[0] == "t") + 1)
        return self.rename[k]

    def leaf(self, txt, cell, w):
        s = self.G.sign(cell, w)
        if s == "f":
            return Out(txt, 20, 4, "F")
        return Out(txt, 20, max(w, 2), ("US" if False else "U") if s == "u" else "S", s == "u" and w >= 2)

    def held(self, e):
        """The name of something that currently contains e."""
        if e.op == "const" or e.w == 0:
            return None
        best = None
        for h, v in self.state.items():
            if v is e:
                if h[0] == "v":
                    return self.leaf(self.name(h[1]), ("v", self.e, h[1]), e.w)
                best = h
        if best:
            a, w = best[1], best[2]
            t = self.G.global_text(a, w, self)
            return self.leaf(t, ("g", a, w), w)
        return None

    def r(self, e):
        """Print an integer expression."""
        G = self.G
        h = self.held(e)
        if h is not None:
            if h.ex == "F":
                G.helpers.add("bits")
                return Out(f"floatToBits({h.t})", 20, 4, "U", True)
            return h
        o, w = e.op, e.w
        if o == "const":
            return self.num(e)
        if o == "phi":
            if e in self.resc:
                return self.fix(self.leaf(self.tname(e), self.ncell(e), w))
            self.need_rescue.add(e)
            return Out("?", 20, max(w, 2), "U")
        if o == "res":
            if e in self.temps:
                return self.fix(self.leaf(self.tname(e), self.ncell(e), w))
            self.uses.append((e, self.pos))
            s = self.defs.get(e)
            if s is None or self.where[e][0] != self.pos[0] or self.where[e][1] >= self.pos[1]:
                self.temps_new.add(e)
                return Out("?", 20, max(w, 2), "U")
            return self.fix(self.inline(s))
        if o in ("init", "junk"):
            return Out("0", 20, 2, "US")
        if o == "sp":
            return self.frame_ptr(0)
        if o in ("add", "sub") and any(isinstance(x, E) and x.op == "sp" for x in e.args):
            b, off = linear(e)
            return self.frame_ptr(off if off < 0x8000 else off - 0x10000)
        if is_float(e):
            G.helpers.add("bits")
            return Out(f"floatToBits({self.fl(e).t})", 20, 4, "U", True)
        if o in ("add", "sub", "mul", "udiv", "umod", "sdiv", "smod", "and", "or", "xor"):
            return self.binop(e)
        if o in ("shl", "shr", "sar"):
            x, n = e.args
            if o == "shl":
                a = self.wide(self.r(x), w)
                if not is_c(n) and w == 1:
                    a = self.r(x)
                return Out(f"{par(a, 11)} << {self.exact(n, 'U').t if not is_c(n) else n.args[0]}", 11, a.cw, ("U" if a.uns else "S") if a.cw == w else "", a.uns)
            a = self.exact(x, "U" if o == "shr" else "S")
            return Out(f"{par(a, 11)} >> {par(self.exact(n, 'U'), 12) if not is_c(n) else n.args[0]}", 11, a.cw, "US" if o == "shr" and is_c(n) else "U" if o == "shr" else "S", a.uns)
        if o == "neg":
            a = self.wide(self.r(e.args[0]), w)
            return Out(f"-{par(a, 15)}", 15, a.cw, ("U" if a.uns else "S") if a.cw == w else "", a.uns)
        if o == "com":
            a = self.wide(self.r(e.args[0]), w)
            return Out(f"~{par(a, 15)}", 15, a.cw, ("U" if a.uns else "S") if a.cw == w else "", a.uns)
        if o in ("zext", "sext"):
            a = self.exact(e.args[0], "U" if o == "zext" else "S")
            return Out(a.t, a.p, a.cw, "US" if o == "zext" else "S", a.uns)
        if o == "byte":
            x, i = e.args
            if i == 0:
                a = self.r(x)
                return Out(a.t, a.p, a.cw, "", a.uns)
            a = self.exact(x, "U")
            return Out(f"{par(a, 11)} >> {8 * i}", 11, a.cw, "US" if i == x.w - 1 else "", a.uns)
        if o == "lo":
            a = self.r(e.args[0])
            return Out(a.t, a.p, a.cw, "", a.uns)
        if o == "sfill":
            a = self.exact(e.args[0], "S")
            return Out(f"{par(a, 11)} < 0 ? 0xFF : 0", 3, 2, "US")
        if o == "swap":
            a = self.exact(e.args[0], "U")
            return Out(f"{par(a, 11)} << 4 | {par(a, 11)} >> 4", 6, 2, "")
        if o == "b2i":
            c = self.cond(e.args[0])
            return Out(c.t, c.p, 2, "US")
        if o == "cat":
            parts = []
            for i, b in enumerate(e.args):
                if is_c(b, 0):
                    continue
                a = self.exact(b, "U")
                if i:
                    a = Out(f"({RAWT['u', w]}){par(a, 15)}", 15, w, "U", True)
                    parts.append(Out(f"{a.t} << {8 * i}", 11, w, "U", True))
                else:
                    parts.append(a)
            return Out(" | ".join(par(x, 7) for x in parts[::-1]) or "0", 6 if len(parts) > 1 else parts[0].p, w, "U", True)
        if o in ("f2i", "f2u"):
            return Out(f"({'long' if o == 'f2i' else 'unsigned long'}){par(self.fl(e.args[0]), 15)}", 15, 4, "S" if o == "f2i" else "U", o == "f2u")
        if o in ("fcmp", "fcmpg", "funord"):
            a, b = self.fl(e.args[0]), self.fl(e.args[1])
            G.helpers.add("fcmp")
            return Out(f"compareFloats({a.t}, {b.t}, {int(o == 'fcmpg')})", 20, 2, "S")
        raise Unsupported(f"cannot print {o}")

    def fix(self, o):
        if o.ex == "F":
            self.G.helpers.add("bits")
            return Out(f"floatToBits({o.t})", 20, 4, "U", True)
        return o

    def num(self, e, ctx=None):
        v, w = e.args[0], e.w
        s = sval(e)
        if w == 2 and ctx != "U" and s < 0:
            return Out(str(s) if s > -4096 else hex(v), 15 if s > -4096 else 20, 2, "S" if s > -4096 else "U", s <= -4096)
        if w == 1:
            return Out(str(v), 20, 2, "US" if v < 128 else "U")
        if w == 4 and ctx != "U" and s < 0:
            return Out(f"{s}L" if s != -2 ** 31 else "(-2147483647L - 1)", 15, 4, "S")
        if w == 2:
            return Out(f"{v}U" if v > 32767 else str(v), 20, 2, "US" if v < 32768 else "U", v > 32767)
        if v > 0x7FFFFFFF:
            return Out(f"{v}UL", 20, 4, "U", True)
        return Out(f"{v}" if v < 32768 else f"{v}L", 20, 4 if v > 32767 else 2, "US")

    def wide(self, o, w):
        """Make sure arithmetic happens in at least w bytes."""
        if w == 4 and o.cw < 4:
            u = "S" not in o.ex
            return Out(f"({'unsigned long' if u else 'long'}){par(o, 15)}", 15, 4, o.ex, u)
        return o

    def exact(self, e, want):
        """Print e so that its C value is exactly the unsigned ('U') or signed ('S') value."""
        if is_c(e):
            v, w = e.args[0], e.w
            if want == "S":
                s = sval(e)
                o = self.num(e) if s >= 0 or w != 1 else Out(str(s), 15, 2, "S")
                if s < 0 and "S" not in o.ex:
                    o = Out(f"(int){hex(v)}", 15, 2, "S")
                return o
            return self.num(e, "U")
        o = self.r(e)
        if want in o.ex:
            return o
        t = CT[want.lower(), e.w] if not (want == "S" and e.w == 1) else "int8_t"
        return Out(f"({t}){par(o, 15)}", 15, max(e.w, 2), want, want == "U" and e.w >= 2)

    def binop(self, e):
        o, w = e.op, e.w
        x, y = e.args
        if o == "add" and w > 1:        # (x << 1) + x is how the chip triples
            for s, z in ((x, y), (y, x)):
                if s.op == "shl" and s.args[0] is z and is_c(s.args[1]) and s.args[1].args[0] < 8 * w - 1:
                    return self.binop(raw("mul", w, z, const((1 << s.args[1].args[0]) + 1, w)))
        sym = {"add": "+", "sub": "-", "mul": "*", "udiv": "/", "umod": "%", "sdiv": "/", "smod": "%", "and": "&", "or": "|", "xor": "^"}[o]
        p = PREC[sym]
        if o in ("udiv", "umod", "sdiv", "smod"):
            k = "U" if o[0] == "u" else "S"
            a, b = self.exact(x, k), self.exact(y, k)
            if k == "S" and (a.uns or b.uns) and w == max(a.cw, b.cw):
                a = Out(f"({CT['s', w]}){par(a, 15)}", 15, w, "S") if a.uns else a
                b = Out(f"({CT['s', w]}){par(b, 15)}", 15, w, "S") if b.uns else b
            if k == "U" and w > 1 and not a.uns and not b.uns and w == max(a.cw, b.cw) and not (a.ex == "US" or b.ex == "US"):
                a = Out(f"({CT['u', w]}){par(a, 15)}", 15, w, "U", True)
            return Out(f"{par(a, p)} {sym} {par(b, p + 1)}", p, max(a.cw, b.cw), "US" if k == "U" and w == 1 else k, a.uns or b.uns)
        if o == "add" and is_c(y) and sval(y) < 0 and w > 1 or o == "add" and is_c(y) and w == 1 and sval(y) < 0:
            sym, p, y = "-", 12, const(-sval(y), w)
        a, b = self.r(x), self.num(y, "U") if is_c(y) and o in ("and", "or", "xor") else self.r(y)
        if is_c(y) and o in ("and", "or", "xor") and y.args[0] > 9:
            b = Out(hex(y.args[0]).replace("0x", "0x") + ("U" if y.args[0] > 32767 and w == 2 else "UL" if y.args[0] > 0x7FFFFFFF else ""), 20, 4 if y.args[0] > 0xFFFF else 2, b.ex, b.uns)
        if w == 4:
            if a.cw < 4 and b.cw < 4:
                a = self.wide(a, 4)
            for q in (0, 1):     # a narrower operand must be exact before it is widened
                z, oz = (x, a) if q == 0 else (y, b)
                if oz.cw < 4 and not oz.ex:
                    oz = self.exact(z, "U")
                    if q == 0:
                        a = oz
                    else:
                        b = oz
        cw, uns = max(a.cw, b.cw), a.uns and a.cw == max(a.cw, b.cw) or b.uns and b.cw == max(a.cw, b.cw)
        if o == "and" and is_c(y) and y.args[0] < 1 << (8 * w - 1):
            ex = "US"
        elif o in ("and", "or", "xor"):
            ex = "".join(c for c in "US" if c in a.ex and c in b.ex)
            if cw == w and not ex:
                ex = "U" if uns else "S"
        else:
            ex = ("U" if uns else "S") if cw == w else ""
        q = p + 1 if sym == "-" else p
        lp = p if sym not in ("&", "|", "^") else 11 if False else p
        A, Bt = par(a, lp), par(b, q)
        if sym in "&|^":
            A = f"({a.t})" if 3 < a.p < 13 and a.p != p else A
            Bt = f"({b.t})" if 3 < b.p < 13 and b.p != p else Bt
        return Out(f"{A} {sym} {Bt}", p, cw, ex, uns)

    def fl(self, e):
        """Print a value as a float."""
        h = self.held(e)
        if h is not None:
            if h.ex == "F":
                return h
        elif e.op == "const":
            f = struct.unpack("<f", struct.pack("<I", e.args[0]))[0]
            if f == f and abs(f) != float("inf"):
                t = shortest(f)
                if "." not in t and "e" not in t:
                    t += ".0"
                return Out(t, 15 if f < 0 else 20, 4, "F")
        elif e.op in FOPS:
            a, b = self.fl(e.args[0]), self.fl(e.args[1])
            p = PREC[FOPS[e.op]]
            return Out(f"{par(a, p)} {FOPS[e.op]} {par(b, p + 1)}", p, 4, "F")
        elif e.op in ("i2f", "u2f"):
            a = self.exact(e.args[0], "S" if e.op == "i2f" else "U")
            return Out(f"(float){par(a, 15)}", 15, 4, "F")
        elif e.op == "xor" and is_c(e.args[1], 0x80000000):
            return Out(f"-{par(self.fl(e.args[0]), 15)}", 15, 4, "F")
        elif e.op == "and" and is_c(e.args[1], 0x7FFFFFFF):
            return Out(f"fabs({self.fl(e.args[0]).t})", 20, 4, "F")
        elif e.op in ("phi", "res") and self.G.sign(self.ncell(e), 4) == "f":
            if e in self.temps or e in self.resc:
                return Out(self.tname(e), 20, 4, "F")
            if e.op == "phi":
                self.need_rescue.add(e)
                return Out("?", 20, 4, "F")
            self.uses.append((e, self.pos))
            if self.where[e][0] != self.pos[0] or self.where[e][1] >= self.pos[1]:
                self.temps_new.add(e)
                return Out("?", 20, 4, "F")
            return self.inline(self.defs[e])
        self.G.helpers.add("bits")
        a = self.r(e)
        return Out(f"bitsToFloat({a.t})", 20, 4, "F")

    def cond(self, c):
        o = c.op
        if o == "const":
            return Out(str(c.args[0]), 20, 2, "US")
        if o == "not":
            a = self.cond(c.args[0])
            return Out(f"!{par(a, 15)}", 15, 2, "US")
        if o in ("band", "bor"):
            s = "&&" if o == "band" else "||"
            a, b = self.cond(c.args[0]), self.cond(c.args[1])
            return Out(f"{par(a, PREC[s] + (o == 'band'))} {s} {par(b, PREC[s] + 1)}", PREC[s], 2, "US")
        x, y = c.args
        # float comparisons: the helper returned a sign that is now compared with zero
        for u, v, flip in ((x, y, False), (y, x, True)):
            if u.op in ("fcmp", "fcmpg") and is_c(v, 0):
                k = {"eq": "==", "ne": "!="}.get(o)
                neg = False
                if not k:
                    lt = (o == "slt") != flip if False else None
                    if not flip:      # sign < 0  /  sign >= 0
                        k, neg = ("<", o == "sge") if u.op == "fcmp" else (">=", o == "slt")
                    else:             # 0 < sign  /  0 >= sign
                        k, neg = ("<=", o == "slt") if u.op == "fcmp" else (">", o == "sge")
                a, b = self.fl(u.args[0]), self.fl(u.args[1])
                t = f"{par(a, 10)} {k} {par(b, 11)}"
                return Out(f"!({t})", 15, 2, "US") if neg else Out(t, 10 if k not in ("==", "!=") else 9, 2, "US")
        sym = {"eq": "==", "ne": "!=", "ult": "<", "uge": ">=", "slt": "<", "sge": ">="}[o]
        if o in ("eq", "ne"):
            a = self.r(x)
            b = self.r(y) if not is_c(y) else None
            want = "S" if "S" in a.ex and (b is None or "S" in b.ex) else "U"
            if is_c(y, 0) and x.op == "and" and is_c(x.args[1]) or is_c(y, 0) and x.w == 1 and x.op == "res" and a.t.endswith(")") and False:
                return Out(par(a, 9) if o == "ne" else f"!{par(a, 15)}", a.p if o == "ne" else 15, 2, "US")
            if x.w >= 2 and a.cw == x.w and not a.ex and (b is None or b.cw == x.w):   # same size: only the bits matter
                b = b or self.num(y)
                if b.cw <= x.w and not (b.cw < x.w and "S" not in b.ex and "U" not in b.ex):
                    return Out(f"{par(a, 10)} {sym} {par(b, 10)}", 9, 2, "US")
        else:
            want = "U" if o[0] == "u" else "S"
        a, b = self.exact(x, want), self.exact(y, want)
        if is_c(y) and x.w == 2 and any(self.isptr(t) for t in split_addr(x)[1]):
            q = self.ptr_text(y)
            end = next((v for v in self.G.vars if v[1] == y.args[0] and v[2] == "array"), None)
            if end and not self.G.flat:      # one past the last entry
                q = Out(f"(uint16_t)&{end[4]}[{(end[1] - end[0]) // end[3]}]", 15, 2, "U", True)
            if "&" in q.t or "(uint16_t)" in q.t:
                a, b = self.r(x) if o in ("eq", "ne") else self.exact(x, "U"), q
                return Out(f"{par(a, 10)} {sym} {par(b, 11)}", 9, 2, "US")
        if is_c(y) and o in ("slt", "sge") and 0 < sval(y) and (sval(y) - 1) % 10 == 0 and sval(y) > 1:
            sym, b = {"<": "<=", ">=": ">"}[sym], self.exact(const(y.args[0] - 1, y.w), want)
        elif is_c(y, 1) and o in ("slt", "sge"):
            sym, b = {"<": "<=", ">=": ">"}[sym], Out("0", 20, 2, "US")
        if want == "S" and max(a.cw, b.cw) == x.w and (a.uns or b.uns):
            a = Out(f"({CT['s', x.w]}){par(a, 15)}", 15, x.w, "S") if a.uns else a
            b = Out(f"({CT['s', x.w]}){par(b, 15)}", 15, x.w, "S") if b.uns else b
        if want == "U" and o[0] == "u" and x.w >= 2 and a.cw == b.cw == x.w and not (a.uns or b.uns) and not (a.ex == "US" and b.ex == "US"):
            a = Out(f"({CT['u', x.w]}){par(a, 15)}", 15, x.w, "U", True)
        p = PREC[sym]
        A = f"({a.t})" if a.p in (6, 7, 8) else par(a, p)
        return Out(f"{A} {sym} {par(b, p + 1)}", p, 2, "US")

    # -- memory --------------------------------------------------------------------------------------------------------
    def frame_ptr(self, off):
        d = self.frame["depth"]
        self.uses_frame = True
        k = off + d
        return Out(f"(uint16_t)&frame[{k}]", 15, 2, "U", True)

    def lval(self, addr, w, cell, st):
        """The object at an address, as something that can be read or assigned."""
        G = self.G
        base, terms = split_addr(addr)
        ty = RAWT["u", w]
        if base is not None and not terms:
            if st is not None and base < 0x100:
                if w == 2 and base in REG16:
                    return Out(REG16[base], 20, 2, "U", True)
                if w == 1 and base in REG8:
                    return Out(REG8[base], 20, 2, "U")
                return Out(f"*(volatile {ty} *){hex(base)}", 15, max(w, 2), "U", w > 1)
            return self.leaf(G.global_text(base, w, self), ("g", base, w), w)
        sps = [t for t in terms if t.op == "sp"]
        if sps:
            self.uses_frame = True
            off = (base or 0)
            off = off - 0x10000 if off >= 0x8000 else off
            rest = [t for t in terms if t.op != "sp"]
            idx = str(off + self.frame["depth"])
            for t in rest:
                idx += f" + {par(self.r(t), 13)}"
            v = f"frame[{idx}]" if w == 1 else f"*({ty} *)&frame[{idx}]"
            return Out(v, 20 if w == 1 else 15, max(w, 2), "U", w > 1)
        if base is not None and (G.in_ram(base) or G.lib_region(base)) and not any(self.isptr(t) for t in terms):
            idx = terms[0]
            for t in terms[1:]:
                idx = mk("add", 2, idx, t)
            lib = G.lib_region(base)
            v = None if lib else G.find(base)
            if lib:
                k = base - lib[1]
                it = self.r(idx)
                return Out(f"{lib[0]}[{par(it, 12) if k else it.t}{f' + {k}' if k else ''}]" if w == 1 else f"*(volatile {ty} *)({lib[0]} + {k} + {par(it, 13)})", 20 if w == 1 else 15, max(w, 2), "U", w > 1)
            if v is not None and not G.flat:
                sc = scale(idx, w)
                if v[2] == "array" and v[3] == w and sc is not None and (base - v[0]) % w == 0:
                    k = (base - v[0]) // w
                    it = self.r(sc)
                    return self.leaf(f"{v[4]}[{times(par(it, 12) if k else it.t)}{f' + {k}' if k else ''}]", ("ga", v[0], w), w)
                sc = scale(idx, v[3]) if v[2] == "array" and v[3] > w else None
                if sc is not None and not st and (base - v[0]) % v[3] == 0:      # only the low part of an entry is needed
                    k = (base - v[0]) // v[3]
                    it = self.r(sc)
                    o = Out(f"({CT['u', w]}){v[4]}[{times(par(it, 12) if k else it.t)}{f' + {k}' if k else ''}]", 15, max(w, 2), "U", w > 1)
                    return o
                it = self.r(idx)
                k = base - v[0]
                return Out(f"*({ty} *)((uint8_t *){'&' if v[2] != 'array' else ''}{v[4]} + {k} + {par(it, 13)})", 15, max(w, 2), "U", w > 1)
            if G.flat:
                it = self.r(idx)
                return Out(f"*({ty} *)&memory[{base - 0x100} + {par(it, 13)}]", 15, max(w, 2), "U", w > 1)
        # a computed address
        k = 0
        if base is not None and terms:
            k = base if base < 0x8000 else base - 0x10000
            e = terms[0]
            for t in terms[1:]:
                e = mk("add", 2, e, t)
        else:
            e = addr
        a = self.r(e)
        if 0 <= k < 256 and k % w == 0 and k:
            return Out(f"(({ty} *){par(a, 15)})[{k // w}]", 20, max(w, 2), "U", w > 1)
        at = par(a, 15) if not k else f"({par(a, 12)} {'+' if k > 0 else '-'} {abs(k)})"
        return Out(f"*({ty} *){at}", 15, max(w, 2), "U", w > 1)

    def isptr(self, t):
        c = self.ncell(t)
        return c is not None and self.G.cell(c) in self.G.ptrset

    def ptr_text(self, e):
        """An address as a 16-bit number."""
        G = self.G
        h = self.held(e)
        if h is not None:
            return h
        base, terms = split_addr(e)
        if base is not None and not terms and base >= 0x100:
            t = G.address_text(base, self)
            if t:
                return Out(f"(uint16_t){t}", 15, 2, "U", True)
        if base is not None and terms and G.in_ram(base) and not any(self.isptr(t) or t.op == "sp" for t in terms):
            t = G.address_text(base, self)
            idx = terms[0]
            for q in terms[1:]:
                idx = mk("add", 2, idx, q)
            if t:
                return Out(f"(uint16_t){t} + {par(self.r(idx), 13)}", 12, 2, "U", True)
        return self.r(e)

    def inline(self, s):
        """Print a load or call right where its value is used."""
        if s.kind == "let":
            return self.r(s.a[0])
        if s.kind == "load":
            if s.space == "flash":
                return self.flash_load(s)
            return self.lval(s.a[0], s.res.w, self.ncell(s.res), 0)
        return self.call_out(s)

    def flash_load(self, s):
        G, w = self.G, s.res.w
        base, terms = split_addr(s.a[0])
        fn = {1: "pgm_read_byte", 2: "pgm_read_word", 4: "pgm_read_dword"}[w]
        if base is not None and terms and not any(self.isptr(t) for t in terms):
            t = G.table(base)
            idx = terms[0]
            for q in terms[1:]:
                idx = mk("add", 2, idx, q)
            if w == 2 and t.startswith("port_to"):
                return Out(f"{fn}(&{t}[{self.r(scale(idx, 2)).t}])" if scale(idx, 2) is not None else f"{fn}((const uint8_t *){t} + {par(self.r(idx), 12)})", 20, 2, "U", True)
            return Out(f"{fn}(&{t}[{self.r(idx).t}])", 20, max(w, 2), "U", w > 1)
        return Out(f"{fn}({self.r(s.a[0]).t})", 20, max(w, 2), "U", w > 1)

    # -- calls ---------------------------------------------------------------------------------------------------------
    def call_out(self, s):
        G = self.G
        t = s.info
        w = s.res.w if s.res is not None else 0
        if s.kind == "icall":
            a = [self.ptr_text(x) for x in s.a]
            if G.p.funcs[self.e].isr:
                return Out(f"((void (*)()){par(a[0], 15)})()", 20, 2, "")
            return Out(f"((uint16_t (*)(uint16_t, uint16_t, uint16_t)){par(a[0], 15)})({', '.join(x.t for x in a[1:])})", 20, 2, "U", True)
        lib = G.summ[t].lib if t else None
        if lib is None:
            args = []
            for g, v in list(zip(G.summ[t].params, s.a)):
                c = ("p", t, g)
                args.append(self.assign_text(v, c, len(g)))
            txt = f"{G.fnames[t]}({', '.join(args[::-1])})"
            if s.res is None:
                return Out(txt, 20, 2, "")
            return self.leaf(txt, ("r", t), w)
        if lib.name in api.LIBC:
            return self.libc_call(lib, s)
        tpl = api.API[lib.name]
        vals = {}
        it = iter(s.a)
        for p in lib.params:
            if "r" in p:
                vals[p["n"]] = (next(it), p)
            elif p.get("s"):
                a = lib.binds.get(("D", p["s"][0]), G.syms.get(p["s"][0]))
                vals[p["n"]] = (const((a or 0) + p["s"][1], 2), {**p, "sym": p["s"][0]})
            elif "c" in p:
                vals[p["n"]] = (const(p["c"], p["w"] or 2), p)
            else:
                vals[p["n"]] = (None, p)

        def sub(m):
            n, _, k = m[1].partition(":")
            if n not in vals or vals[n][0] is None:
                if n == "this":
                    d = G.target(s)
                    return "Serial" if d is None else self.arg_text(d, {"t": "Print*"}, "", "this", lib)
                return DEFAULTS.get(k, "0")
            v, p = vals[n]
            return self.arg_text(v, p, k, n, lib)
        txt = re.sub(r"\{([^}]+)\}", sub, tpl)
        if lib.name == "_ZN14HardwareSerial5writeEh":
            q = next((v for v, p in vals.values() if v is not None and p["n"] == "c"), None)
            if q is not None and is_c(q) and (32 <= q.args[0] < 127 or q.args[0] in (9, 10, 13)):
                txt = f"Serial.print({charlit(q.args[0])})"
        txt = cleanup_call(txt)
        ret = lib.ret[0]
        if s.res is None:
            return Out(txt, 20, 2, "")
        if ret in ("float", "double"):
            return Out(txt, 20, 4, "F")
        if ret.endswith("*"):
            return Out(f"(uint16_t){'&' if ret == 'String*' else ''}{txt}", 15, 2, "U", True)
        # the C function's own result type decides how its value reads
        rw_ = lib.ret[1]
        uns = "unsigned" in ret or ret == "bool"
        o = Out(txt, 20, max(rw_, 2), "US" if ret == "bool" or rw_ == 1 and uns else "U" if uns else "S", uns and rw_ > 1)
        if lib.name == "digitalRead":
            o.ex = "US"
        if w < rw_:
            o.ex = ""
        return o

    def libc_call(self, lib, s):
        ts, ret = api.LIBC[lib.name]
        out = []
        for k, v in zip(ts, s.a):
            if k == "p":
                out.append(f"(char *){par(Out(*self.pt(v)), 15)}" if not self.str_of(v) else self.str_of(v))
            elif k == "f":
                out.append(self.fl(v).t)
            elif k == "e":
                out.append(f"(uint8_t *){par(self.r(v), 15)}")
            else:
                out.append(self.exact(v, "U" if k in "uL" else "S").t)
        n = api.LIBC_NAME.get(lib.name, lib.name)
        t = f"{n}({', '.join(out)})"
        if ret == "ptr":
            return Out(f"(uint16_t){t}", 15, 2, "U", True)
        if ret == "float":
            return Out(t, 20, 4, "F")
        return Out(t, 20, 4 if ret in ("long", "ulong") else 2, "U" if ret in ("uint", "ulong") else "U" if ret == "byte" else "S", ret in ("uint", "ulong"))

    def pt(self, v):
        o = self.ptr_text(v)
        t = o.t[10:] if o.t.startswith("(uint16_t)") and o.p == 15 else o.t
        return t, o.p, o.cw, o.ex, o.uns

    def str_of(self, v):
        if is_c(v) and v.args[0] >= 0x100 and not self.G.flat or is_c(v) and self.G.flat and not self.G.written(v.args[0], 1):
            a = v.args[0]
            g = self.G.find(a) if not self.G.flat else None
            if a not in self.G.p.ram_init or (g and self.G.written(g[0], g[1] - g[0])):
                return None
            t = self.G.const_text(a)
            if t:
                self.G.literals.add(a)
                return t
        return None

    def arg_text(self, v, p, k, n, lib):
        G = self.G
        if n == "this" and not k or p["t"] in ("Print*", "HardwareSerial*", "Stream*", "TwoWire*"):
            if is_c(v) and G.serial is not None and v.args[0] == G.serial or p.get("sym") == "Serial" and (not is_c(v) or v.args[0] in (0, G.serial)):
                return "Serial"
            if p["t"] == "TwoWire*" or p.get("sym") == "Wire":
                return "Wire"
            if is_c(v) and v.args[0] == G.syms.get("Wire"):
                return "Wire"
            d = G.device(v)
            if d:
                return d
            return f"(*({p['t'].replace('*', ' *')}){par(Out(*self.pt(v)), 15)})"
        if k == "String":
            if is_c(v):
                g = G.find(v.args[0]) if not G.flat else None
                if g and g[2] == "obj" and g[0] == v.args[0]:
                    return g[4]
            return f"(*(String *){par(Out(*self.pt(v)), 15)})"
        if k == "ptr":
            return f"(void *){par(Out(*self.pt(v)), 15)}"
        if k == "str":
            t = self.str_of(v)
            return t or f"(const char *){par(Out(*self.pt(v)), 15)}"
        if k in ("cbuf", "buf"):
            t = self.str_of(v) if k == "cbuf" else None
            return ("(char *)" + t if t else None) or f"({'char' if k == 'cbuf' else 'const uint8_t'} *){par(Out(*self.pt(v)), 15)}"
        if k == "fstr":
            if is_c(v):
                a, b = v.args[0], bytearray()
                while a < len(G.p.code) and G.p.code[a] and len(b) < 400:
                    b.append(G.p.code[a])
                    a += 1
                if all(32 <= c < 127 or c in (9, 10, 13) for c in b):
                    return f"F({quote(bytes(b))})"
            return f"(const __FlashStringHelper *){par(self.r(v), 15)}"
        if k == "fn":
            if is_c(v) and v.args[0] * 2 in G.fnames:
                return G.fnames[v.args[0] * 2]
            raise Unsupported("interrupt handler chosen at run time")
        if is_c(v):
            c = v.args[0]
            m = {"mode": {0: "INPUT", 1: "OUTPUT", 2: "INPUT_PULLUP"}, "level": {0: "LOW", 1: "HIGH"}, "order": {0: "LSBFIRST", 1: "MSBFIRST"},
                 "edge": {1: "CHANGE", 2: "FALLING", 3: "RISING", 0: "LOW"}, "base": {10: "DEC", 16: "HEX", 8: "OCT", 2: "BIN"}, "config": {6: "SERIAL_8N1"},
                 "look": {0: "SKIP_ALL", 1: "SKIP_NONE", 2: "SKIP_WHITESPACE"}, "apin": {i: f"A{i}" for i in range(6)} | {14 + i: f"A{i}" for i in range(6)}}.get(k, {})
            if c in m:
                return m[c]
            if k == "char":
                return charlit(c & 255) or f"(char){c & 255}"
        if k == "look":
            return f"(LookaheadMode){par(self.r(v), 15)}"
        if p["t"] in ("float", "double"):
            return self.fl(v).t
        s = "U" if "unsigned" in p["t"] or k in ("byte", "ulong", "uint") else "S"
        o = self.exact(v, s)
        if v.w == 1 and p["t"] == "unsigned char" and not k or k == "level":      # cut to a byte by the call itself
            o = self.r(v)
            m = re.fullmatch(r"\(+byte\)(\w+(?:\[[^\[\]]*\])?)\)?", o.t)
            return m[1] if m else o.t
        cast = {"char": "char", "byte": "byte", "ulong": "unsigned long", "uint": "unsigned int", "long": "long", "int": "int"}.get(k)
        if cast:
            real = self.ctype_is(v, o)
            if real != cast:
                if is_c(v) and cast in ("int",) and o.cw == 2 and not o.uns:
                    return o.t
                if is_c(v) and cast == "long":
                    return o.t.rstrip("L") + "L"
                return f"({cast}){par(o, 15)}"
        return o.t

    def ctype_is(self, v, o):
        """The C type of a bare variable, else of the arithmetic."""
        m = re.fullmatch(r"(?:\((char|byte|unsigned long|unsigned int|long|int)\)).*", o.t)
        if m and o.p == 15:
            return m[1]
        if o.p == 20 and v.w == 1 and o.t[-1] != ")":
            return "char" if "S" == o.ex else "byte" if not is_c(v) else "int"
        if o.p == 20 and v.w == 1:
            return "?"
        return ("unsigned " if o.uns else "") + ("long" if o.cw == 4 else "int")

    # -- statements ------------------------------------------------------------------------------------------------------
    def assign_text(self, v, cell, w):
        """The right-hand side for storing v in a cell."""
        s = self.G.sign(cell, w)
        if s == "f":
            return self.fl(v).t
        if self.G.cell(cell) in self.G.ptrset:
            return self.ptr_text(v).t
        if is_float(v):
            return self.r(v).t
        if is_c(v):
            if s == "s" and w == 1 and charlit(v.args[0]):
                return charlit(v.args[0])
            return self.exact(v, "S" if s == "s" else "U").t
        o = self.r(v)
        if w == 4 and o.cw < 4 and not o.ex:
            o = self.exact(v, "U")
        return o.t

    def clobber(self, pred):
        self.state = {h: v for h, v in self.state.items() if not pred(h, v)}

    def kill_value(self, r):
        self.clobber(lambda h, v: r in v.deps)

    def simulate(self, emit):
        """Walk the blocks, tracking what every variable holds. With emit, also produce text."""
        self.entry_state = {}
        preds = {a: [] for a in self.order}
        for a in self.order:
            for s in dict.fromkeys(succs(self.B[a].term)):
                preds[s].append(a)
        self.need_rescue, self.temps_new = set(), set()
        self.uses = []
        outs = {}
        self.text, self.edges, self.conds = {}, {}, {}
        for it in range(200):
            changed = False
            for a in self.order:
                ins = [outs[p, a] for p in preds[a] if (p, a) in outs]
                if a == self.e:
                    st = {("v", self.cls(raw("phi", len(g), self.e, g, "param"))): raw("phi", len(g), self.e, g, "param") for g in self.l.params}
                else:
                    st = dict(ins[0])
                    for o in ins[1:]:
                        st = {h: v for h, v in st.items() if o.get(h) is v}
                self.state = st
                mine = [raw("phi", len(g), a, g) for g in self.B[a].phis]
                for p in mine:
                    c = ("v", self.cls(p))
                    self.clobber(lambda h, v: p in v.deps and h != c)
                for p in mine:
                    if p in self.livephi:
                        self.state[("v", self.cls(p))] = p
                self.run_block(a)
                for s in dict.fromkeys(succs(self.B[a].term)):
                    keep = self.state
                    self.state = dict(self.state)
                    self.edges[a, s] = self.edge_assign(a, s)
                    if outs.get((a, s)) != self.state:
                        outs[a, s] = self.state
                        changed = True
                    self.state = keep
            if not changed:
                break
        # the final pass is the one whose uses count
        if not emit:
            return
        return

    def run_block(self, a):
        b = self.B[a]
        lines = self.text[a] = []
        for p in [raw("phi", len(g), a, g) for g in b.phis] + ([raw("phi", len(g), a, g, "param") for g in self.l.params] if a == self.e else []):
            if p in self.resc:
                self.pos = (a, -1)
                lines.append(f"{self.tname(p)} = {self.name(p)};")
        for k, s in enumerate(b.stmts):
            self.pos = (a, k)
            self.stmt(s, lines)
        self.pos = (a, len(b.stmts))
        self.hoist(a, lines)
        self.pos = (a, len(b.stmts) + 1)
        if b.term[0] == "br":
            self.conds[a] = (self.cond(b.term[1]).t, self.cond(opposite(b.term[1])).t)
        elif b.term[0] == "sw":
            self.conds[a] = self.exact(b.term[1], "U").t
        elif b.term[0] == "ret" and self.f.rets:
            v = self.retval(a)
            self.conds[a] = self.assign_text(v, ("r", self.e), len(self.f.rets)) if not any(x.op in ("junk", "init") for x in walk(v)) else "0"

    def stmt(self, s, lines):
        k = s.kind
        G = self.G
        if k == "load":
            r = s.res
            if r in self.temps:
                self.kill_value(r)
                o = self.flash_load(s) if s.space == "flash" else self.lval(s.a[0], r.w, self.ncell(r), 0)
                self.defx[self.tname(r)] = (o, r)
                lines.append(f"{self.tname(r)} = {self.as_cell(o, self.ncell(r), r.w)};")
            else:
                self.kill_value(r)
                if r not in self.used and s.space == "io":
                    lines.append(f"(void){self.lval(s.a[0], r.w, None, 0).t};")
            if s.space == "ram" and is_c(s.a[0]) and not self.volatile(s.a[0].args[0]):
                self.state[("g", s.a[0].args[0], r.w)] = r
                self.loaded = True
        elif k == "let":
            if s.res in self.used:
                self.defx[self.tname(s.res)] = (self.r(s.a[0]), s.res)
                lines.append(f"{self.tname(s.res)} = {self.assign_text(s.a[0], self.ncell(s.res), s.res.w)};")
        elif k == "store":
            a, v = s.a
            cell = self.gcell(a, v.w) if s.space == "ram" else None
            L = self.lval(a, v.w, cell, 1)
            const_g = s.space == "ram" and is_c(a)
            base, _ = split_addr(a)
            if s.space == "ram" and (L.p == 15 or L.t.startswith("((") or L.t.startswith("frame")) or not cell:
                R = self.r(v).t if not (is_c(v) and s.space == "io") else (str(v.args[0]) if v.args[0] < 10 else hex(v.args[0]))
                if cell and G.cell(cell) in G.ptrset:
                    R = self.ptr_text(v).t
                if v.w == 4:
                    R = self.assign_text(v, ("none",), 4) if not is_float(v) else R
            else:
                R = self.assign_text(v, cell, v.w) if const_g else self.assign_text(v, ("ga", G.find(base)[0] if not G.flat and G.find(base) else base, v.w), v.w)
            m = re.fullmatch(re.escape(L.t) + r" ([-+*/|&^]) (.+)", R)
            if m and balanced(m[2]) and (m[1] in "+-|&^*") and not re.search(r" [-+|&^<>=?] ", strip_par(m[2])) and L.t.count("(") == 0:
                if m[1] in "+-" and m[2] == "1":
                    lines.append(f"{L.t}{m[1] * 2};")
                else:
                    lines.append(f"{L.t} {m[1]}= {m[2]};")
            else:
                lines.append(f"{L.t} = {R};")
            if s.space == "ram":
                if const_g:
                    x, w = a.args[0], v.w
                    self.clobber(lambda h, _: h[0] == "g" and h[1] < x + w and x < h[1] + h[2])
                    if not self.volatile(x) and v.op != "const" and not G.lib_region(x):
                        self.state[("g", x, w)] = v
                else:
                    self.clobber(lambda h, _: h[0] == "g")
        elif k in ("call", "icall"):
            if k == "call" and s.info == 0:
                return
            lib = G.summ[s.info].lib if k == "call" else None
            if lib and lib.name in api.DROP:
                return
            r = s.res
            if r is not None:
                self.kill_value(r)
            if r is None or r not in self.used:
                lines.append(re.sub(r"^\(uint16_t\)&?(?=[\w(])", "", self.call_out(s).t) + ";")
            elif r in self.temps:
                o = self.call_out(s)
                self.defx[self.tname(r)] = (o, r)
                lines.append(f"{self.tname(r)} = {self.as_cell(o, self.ncell(r), r.w)};")
            if not lib or any(p.get("t", "").endswith("*") and p["n"] != "this" for p in lib.params) or getattr(lib, "asm", 0):
                self.clobber(lambda h, _: h[0] == "g")
        elif k in ("cli", "sei"):
            lines.append({"cli": "noInterrupts();", "sei": "interrupts();"}[k])
        elif k == "push":
            pass
        elif k == "raw":
            lines.append(s.info(self) if callable(s.info) else s.info)
        else:
            lines.append({"nop": "asm volatile(\"nop\");", "wdr": "asm volatile(\"wdr\");", "sleep": "asm volatile(\"sleep\");"}[k])

    def as_cell(self, o, cell, w):
        s = self.G.sign(cell, w)
        if s == "f" and o.ex != "F":
            self.G.helpers.add("bits")
            return f"bitsToFloat({o.t})"
        if s != "f" and o.ex == "F":
            self.G.helpers.add("bits")
            return f"floatToBits({o.t})"
        return o.t

    def volatile(self, a):
        return any(x in self.G.isrvars for x in range(a, a + 4)) or bool(self.G.lib_region(a))

    def pending(self, a, s):
        """Assignments that the edge a -> s has to make."""
        out = []
        for g, vals in self.B[s].phis.items():
            p = raw("phi", len(g), s, g)
            if p in self.livephi:
                v = vals[a]
                if self.state.get(("v", self.cls(p))) is v:
                    continue
                if any(x.op in ("junk", "init") for x in walk(v)):
                    continue
                out.append((p, v))
        return out

    def do_assign(self, todo, lines):
        """A set of simultaneous assignments, ordered so that nothing is overwritten before it is read."""
        todo = list(todo)
        while todo:
            pick = 0
            for i, (p, v) in enumerate(todo):
                c = self.cls(p)
                held = self.state.get(("v", c))
                if held is None or not any(held is not None and (held in w.deps or held is w) for q, w in todo if q is not p):
                    pick = i
                    break
            p, v = todo.pop(pick)
            c = self.cls(p)
            t = self.assign_text(v, ("v", self.e, c), p.w)
            n = self.name(p)
            m = re.fullmatch(re.escape(n) + r" ([-+*|&^]) (.+)", t)
            if m and balanced(m[2]) and not re.search(r" [-+|&^<>=?*/%] ", strip_par(m[2])):
                lines.append(f"{n}{m[1] * 2};" if m[1] in "+-" and m[2] == "1" else f"{n} {m[1]}= {m[2]};")
            elif t != n:
                lines.append(f"{n} = {t};")
            self.state[("v", c)] = v
        return lines

    def edge_assign(self, a, s):
        self.pos = (a, len(self.B[a].stmts) + 2)
        return self.do_assign(self.pending(a, s), [])

    def hoist(self, a, lines):
        """Move edge assignments ahead of the branch when the other way out does not need the old value."""
        t = self.B[a].term
        ss = list(dict.fromkeys(succs(t)))
        if len(ss) == 1:
            return
        if t[0] != "br":
            return
        for s, o in ((ss[0], ss[1]), (ss[1], ss[0])):
            if any(a in L and o in L and s not in L for L in self.loops()):
                continue        # what happens on leaving a loop is written after it
            todo = self.pending(a, s)
            oth = {self.cls(p): v for p, v in self.pending(a, o)}
            ok = []
            for p, v in todo:
                c = self.cls(p)
                if c in oth and oth[c] is not v:
                    continue
                old = self.state.get(("v", c))
                if c not in oth and old is not None and self.needed(old, o, a):
                    continue
                if c not in oth and any(self.cls(q) == c for q in self.livein.get(o, ())):
                    continue
                ok.append((p, v))
            if ok and len(ok) == len(todo):
                self.do_assign(ok, lines)

    def loops(self):
        if self._loops is None:
            self._loops, num, idom = [], self.l.num, self.l.idom

            def dom(x, y):
                while num[y] > num[x]:
                    y = idom[y]
                return x == y
            for a in self.order:
                for h in succs(self.B[a].term):
                    if num[h] <= num[a] and dom(h, a):
                        body, todo = {h}, [a]
                        while todo:
                            x = todo.pop()
                            if x not in body:
                                body.add(x)
                                todo += self.B[x].pred
                        self._loops.append(body)
        return self._loops

    def needed(self, val, blk, frm):
        return any(x in self.livein.get(blk, ()) for x in val.deps | {val})

    def liveness(self):
        use = {}
        for a in self.order:
            b = self.B[a]
            u = set()
            for s in b.stmts:
                for x in s.a:
                    if isinstance(x, E):
                        u |= x.deps
            if b.term[0] in ("br", "sw"):
                u |= b.term[1].deps
            if b.term[0] == "ret" and self.f.rets:
                u |= self.retval(a).deps
            for s in succs(b.term):
                for g, vals in self.B[s].phis.items():
                    if raw("phi", len(g), s, g) in self.livephi:
                        u |= vals[a].deps
            use[a] = {x for x in u if x.op == "phi"}
        self.livein = {a: set() for a in self.order}
        ch = True
        while ch:
            ch = False
            for a in reversed(self.order):
                out = set()
                for s in succs(self.B[a].term):
                    out |= self.livein[s]
                n = (use[a] | out) - {raw("phi", len(g), a, g) for g in self.B[a].phis}
                if n != self.livein[a]:
                    self.livein[a] = n
                    ch = True

    def settle(self):
        """Find the smallest set of extra variables that makes every printed value correct."""
        self.liveness()
        for _ in range(100):
            self.uses_frame = False
            self.simulate(False)
            self.uses = []
            self.need_rescue, self.temps_new = set(), set()
            self.simulate(True)
            new = set(self.temps_new)
            cnt = {}
            for r, pos in set_uses(self.uses):
                cnt.setdefault(r, []).append(pos)
            for r, ps in cnt.items():
                if r in new or r in self.temps:
                    continue
                if len(ps) > 1 or not self.can_inline(r, ps[0]):
                    new.add(r)
            if new <= self.temps and self.need_rescue <= self.resc:
                self.cleanup()
                return
            self.temps |= new
            self.resc |= self.need_rescue
        raise Unsupported("could not schedule the values of a function")

    def cleanup(self):
        """Put values that are used once, right after they were made, where they are used."""
        gone = set()

        def places(n):
            pat, out = re.compile(rf"\b{n}\b"), []
            for a, ls in self.text.items():
                out += [("t", a, i, len(pat.findall(l))) for i, l in enumerate(ls) if pat.search(l)]
            for k, ls in self.edges.items():
                out += [("e", k, i, len(pat.findall(l))) for i, l in enumerate(ls) if pat.search(l)]
            for a, c in self.conds.items():
                c = c if isinstance(c, str) else c[0]
                if pat.search(c):
                    out.append(("c", a, 0, len(pat.findall(c))))
            return out
        for r in list(self.resc):
            n = self.tname(r)
            ps = places(n)
            if any(re.search(rf"\b{n}\b", c[1]) for c in self.conds.values() if not isinstance(c, str)):
                continue
            if len(ps) == 1 and ps[0][0] == "t" and re.fullmatch(rf"{n} = \w+;", self.text[ps[0][1]][ps[0][2]]):
                del self.text[ps[0][1]][ps[0][2]]
                gone.add(r)
        self.resc -= gone
        busy = re.compile(r"[\w\])]\(|\b[A-Z][A-Z0-9]{2,}\b|\*\(|memory\[")
        names = [v[4] for v in self.G.vars if v[-1] is True]
        side = lambda t: bool(busy.search(re.sub(r"\((?:unsigned |volatile )?\w+(?: \*)?\)|\b(?:if|while)\b|\b(?:HIGH|LOW|INPUT|OUTPUT|INPUT_PULLUP|DEC|HEX|OCT|BIN)\b", "", t))) or any(re.search(rf"\b{n}\b", t) for n in names)
        ch = True
        while ch:
            ch = False
            for n, (o, r) in list(self.defx.items()):
                ps = places(n)
                if len(ps) == 1 and ps[0][0] == "t" and re.fullmatch(rf"{n} = [a-z]\w*(?:\[\w+\])?;", self.text[ps[0][1]][ps[0][2]]) and not side(self.text[ps[0][1]][ps[0][2]]):
                    del self.text[ps[0][1]][ps[0][2]]       # looked at, never used
                    del self.defx[n]
                    self.temps.discard(r)
                    ch = True
                    continue
                if len(ps) != 2 or sum(p[3] for p in ps) != 2 or ps[0][0] != "t" or not self.text[ps[0][1]][ps[0][2]].startswith(f"{n} = "):
                    continue
                (_, a, i, _), (kind, b, j, _) = ps
                line = self.text[a][i]
                rhs = line[len(n) + 3:-1]
                s = self.G.sign(self.ncell(r), r.w)
                o = Out(rhs, o.p if rhs == o.t else 0, o.cw, o.ex, o.uns)
                if kind == "t" and b == a and j == i + 1:
                    t = self.text[a][j]
                elif kind == "c" and b == a and i == len(self.text[a]) - 1 and not isinstance(self.conds[a], str):
                    t = self.conds[a][0]
                else:
                    continue
                whole = kind == "t" and re.fullmatch(rf"[^=]*[^=<>!] = {n};", t) and t.split(" = ")[0].count("(") == 0
                same = o.ex == "F" if s == "f" else (("U" if s == "u" else "S") in o.ex if r.w == 1 else o.cw == r.w and o.uns == (s == "u")) and o.ex != "F"
                if not same and not (whole and self.width_of(t.split(" = ")[0]) == (r.w, s)):
                    continue
                if side(rhs) and side(t.split(" = ", 1)[-1] if whole or re.match(r"\w+ = ", t) else t) and not whole:
                    if not re.fullmatch(rf"(?:[\w.]+)\((?:[\w ,']*, )?{n}(?:, [\w ,']*)?\);", t):       # fine when it is simply an argument
                        continue

                def put(t):
                    m = re.search(rf"\b{n}\b", t)
                    l, q = t[:m.start()], t[m.end():]
                    alone = (l == "" or l[-1] in "([" or l.endswith((" = ", "return ", ", ")) or re.search(r"[-+*/|&^]= $", l)) and (q == "" or q[0] in ")];,")
                    if re.search(r"\((?:unsigned |volatile )?(?:int|long|byte|char|float|u?int\d+_t)\)$|[!~-]$", l):
                        alone = False
                        need = o.p < 15
                    else:
                        need = o.p < 13 or o.p == 13 and (l.endswith(("/ ", "% ", "* ")) or q.startswith((" /", " %", " *")))
                    return l + (f"({rhs})" if need and not alone else rhs) + q
                if kind == "t":
                    self.text[a][j] = put(t)
                else:
                    self.conds[a] = tuple(put(x) for x in self.conds[a])
                del self.text[a][i]
                del self.defx[n]
                self.temps.discard(r)
                ch = True

    def width_of(self, n):
        for v in self.G.vars:
            if v[4] == n:
                return v[3], self.G.sign(("g", v[0], v[3]), v[3])
        for c in {self.cls(p) for p in self.livephi}:
            if self.rename.get(c) == n:
                q = self.members(c)[0]
                return q.w, self.G.sign(("v", self.e, c), q.w)
        return None

    def can_inline(self, r, pos):
        a, k = self.where[r]
        if pos[0] != a:
            return False
        s = self.defs[r]
        st = self.B[a].stmts
        for q in st[k + 1:pos[1]]:
            if s.kind == "load" and s.space == "flash":
                continue
            if q.kind == "load" and q.space == "ram" and s.kind == "load":
                continue
            if q.kind == "load" and q.space == "flash":
                continue
            if q.kind == "load" and q.space == "ram" and s.kind != "load":
                if q.res not in self.used or self.G.summ[s.info].lib if s.kind == "call" and s.info else False:
                    continue
                return False
            if q.kind == "load" and q.space == "io" and s.kind == "load" and s.space == "ram":
                continue
            if q.kind == "push":
                continue
            return False
        # anything the address uses must still be valid; the state check covers phis, results need the same care
        return True

    # -- the whole function --------------------------------------------------------------------------------------------
    def tree(self):
        g = Graph(self.e, {a: self.B[a].term for a in self.order}, self.order, self.l.idom)
        return structure(g)

    def decls(self):
        G = self.G
        out = {}
        for c in {self.cls(p) for p in self.livephi}:
            q = next(iter(p for p in self.livephi if self.cls(p) == c))
            if any(len(m.args) > 2 for m in self.members(c)):
                continue
            n = self.name(q)
            out[n] = CT[G.sign(("v", self.e, c), q.w), q.w]
        for r in self.temps | self.resc:
            out[self.tname(r)] = CT[G.sign(self.ncell(r), r.w), r.w]
        return out


def shortest(f):
    """The shortest decimal that is this 4-byte float."""
    for n in range(1, 10):
        t = f"{f:.{n}g}"
        try:
            if struct.pack("<f", float(t)) == struct.pack("<f", f):
                return t
        except OverflowError:
            pass
    return repr(f)


def opposite(c):
    o = {"eq": "ne", "ne": "eq", "ult": "uge", "uge": "ult", "slt": "sge", "sge": "slt"}.get(c.op)
    return raw(o, 0, *c.args) if o else mk("not", 0, c)


def set_uses(us):
    return us


def walk(e, seen=None):
    seen = set() if seen is None else seen
    st = [e]
    while st:
        x = st.pop()
        if x in seen:
            continue
        seen.add(x)
        yield x
        st += [a for a in x.args if isinstance(a, E)]


def is_float(e):
    return e.op in ("fadd", "fsub", "fmul", "fdiv", "i2f", "u2f") or e.op == "xor" and e.w == 4 and is_c(e.args[1], 0x80000000) and is_float(e.args[0])


ALL = 1 << 15     # reaches to the end of whatever is there


def split_addr(a):
    """An address as (constant or None, other terms)."""
    c, ts = 0, []

    def go(e):
        nonlocal c
        if e.op == "const":
            c += e.args[0]
        elif e.op == "add":
            go(e.args[0])
            go(e.args[1])
        else:
            ts.append(e)
    go(a)
    c &= 0xFFFF
    if not ts:
        return c, []
    return (c if c else None), ts


def step_of(i, top=4):
    """A power of two up to top (or, when top is large, any number) that certainly divides i."""
    if i.op == "shl" and is_c(i.args[1]):
        return min(top, 1 << i.args[1].args[0])
    if i.op == "add":
        return math.gcd(step_of(i.args[0], top), step_of(i.args[1], top))
    if i.op == "mul" and is_c(i.args[1]):
        n = i.args[1].args[0]
        return min(top, n if top > 4 else n & -n) or top
    if i.op == "const":
        return min(top, i.args[0] & -i.args[0] or top)
    return 1


def ptr_terms(ts):
    """The term of an address that is most likely the pointer rather than the index."""
    good = [t for t in ts if t.op in ("phi", "res") and t.w == 2]
    return good[:1] if len(good) == 1 or good and all(t.op in ("phi", "res") for t in ts) else good


def scale(idx, w):
    if w == 1:
        return idx
    n = {2: 1, 4: 2}[w]
    if idx.op == "shl" and is_c(idx.args[1]) and idx.args[1].args[0] >= n:
        return mk("shl", 2, idx.args[0], const(idx.args[1].args[0] - n, 1)) if idx.args[1].args[0] > n else idx.args[0]
    if idx.op == "mul" and is_c(idx.args[1]) and idx.args[1].args[0] % w == 0:
        return mk("mul", 2, idx.args[0], const(idx.args[1].args[0] // w, 2))
    if idx.op == "add":
        a, b = scale(idx.args[0], w), scale(idx.args[1], w)
        return mk("add", 2, a, b) if a is not None and b is not None else None
    if idx.op == "const" and idx.args[0] % w == 0:
        return const(idx.args[0] // w, 2)
    return None


def times(t):
    """In an index, a shift is written as the multiplication it stands for."""
    t = re.sub(r"\((\w+) << (\d)\)", lambda m: f"{m[1]} * {1 << int(m[2])}", t)
    return re.sub(r"^(\w+) << (\d)$", lambda m: f"{m[1]} * {1 << int(m[2])}", t)


def balanced(t):
    d = 0
    for c in t:
        d += (c == "(") - (c == ")")
        if d < 0:
            return False
    return d == 0


def strip_par(t):
    out, d = [], 0
    for c in t:
        if c in "([":
            d += 1
        if not d:
            out.append(c)
        if c in ")]":
            d -= 1
    return "".join(out)


DEFAULTS = {"level": "LOW", "base": "DEC", "config": "SERIAL_8N1", "look": "SKIP_ALL", "char": "'\\x01'"}


def libc_params(n):
    ts = api.LIBC[n][0]
    return [{"n": str(i), "t": {"p": "char*", "i": "int", "u": "unsigned int", "f": "double", "l": "long int", "L": "long unsigned int", "e": "int"}[t]} for i, t in enumerate(ts)]


def cleanup_call(t):
    """Leave out arguments that have their default value."""
    t = re.sub(r"^(tone\(.*), 0\)$", r"\1)", t)
    t = re.sub(r"^(Serial\.begin\(.*), SERIAL_8N1\)$", r"\1)", t)
    t = re.sub(r"^(\w+\.print(?:ln)?\(.*), DEC\)$", r"\1)", t)
    t = re.sub(r"^(Serial\.parse(?:Int|Float)\()SKIP_ALL, (?:\(char\)1|'\\x01')\)$", r"\1)", t)
    t = re.sub(r"^(pulseIn(?:Long)?\(.*), 1000000L?\)$", r"\1)", t)
    return t


# -- global names, used by Fn ---------------------------------------------------------------------------------------------
def global_text(self, a, w, fn):
    lib = self.lib_region(a)
    if lib:
        for n in ("timer0_millis", "timer0_overflow_count"):
            if self.syms.get(n) == a and w == 4:
                return n
        k = a - lib[1]
        return f"{lib[0]}[{k}]" if w == 1 else f"*(volatile {RAWT['u', w]} *)({lib[0]} + {k})"
    if self.flat:
        return f"*({RAWT[self.sign(('g', a, w), w), w]} *)&memory[{a - 0x100}]"
    v = self.find(a)
    if v is None:
        return f"*(volatile {RAWT[self.sign(('g', a, w), w), w]} *){hex(a)}"
    if v[2] == "var" and v[0] == a and v[3] == w:
        return v[4]
    if v[2] == "var" and a + w <= v[0] + v[3] and self.sign(("g", v[0], v[3]), v[3]) != "f":
        k = 8 * (a - v[0])
        return f"(({CT[self.sign(('g', a, w), w), w]})" + (f"({v[4]} >> {k}))" if k else f"{v[4]})")
    if v[2] == "array" and v[3] == w and (a - v[0]) % w == 0:
        self.join(("g", a, w), ("ga", v[0], w))
        return f"{v[4]}[{(a - v[0]) // w}]"
    return f"*({RAWT[self.sign(('g', a, w), w), w]} *)((uint8_t *)&{v[4]} + {a - v[0]})"


def address_text(self, a, fn):
    lib = self.lib_region(a)
    if lib:
        return f"({lib[0]} + {a - lib[1]})"
    if self.flat:
        return f"&memory[{a - 0x100}]" if self.in_ram(a) or a == self.p.ram_end else None
    v = self.find(a) or next((v for v in self.vars if v[1] == a), None)
    if v is None:
        return None
    k = a - v[0]
    if v[2] == "array":
        return v[4] if not k else f"&{v[4]}[{k // v[3]}]" if k % v[3] == 0 else f"((uint8_t *){v[4]} + {k})"
    return f"&{v[4]}" if not k else f"((uint8_t *)&{v[4]} + {k})"


Program.global_text = global_text
Program.address_text = address_text
