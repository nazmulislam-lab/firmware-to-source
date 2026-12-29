"""Firmware in, Arduino sketch out."""
import functools
import re

from . import match
from .avr import read_hex
from .emit import CT, RAWT, Fn, Program as Gen
from .expr import E, const, is_c, raw
from .lift import Lifter, live_regs, summarise, user_funcs
from .program import Program, Unsupported
from .structure import ends, has_break

SERIAL_PTRS = {12: 0xC5, 14: 0xC4, 16: 0xC0, 18: 0xC1, 20: 0xC2, 22: 0xC6}   # register addresses kept inside Serial


def analyse(code):
    """Lift every function that is not part of the Arduino library."""
    extra = set()
    while True:
        prog = Program(code)
        for e in extra:
            if e not in prog.funcs:
                prog.add_entry(e)
        match.match_all(prog)
        prog.printers(functools.lru_cache(None)(lambda e: match.is_function(prog, e, "_ZN5Print5writeEPKhj")))
        if prog.vtables:
            if any(e not in prog.funcs for e in prog.vtables.values()):
                for e in prog.vtables.values():
                    if e not in prog.funcs:
                        prog.add_entry(e)
                match.match_all(prog)
            prog.vtables = {a: e for a, e in prog.vtables.items() if not prog.funcs[e].lib}
        summ = summarise(prog)
        if any(getattr(f, "maybe_tone", False) for f in prog.funcs.values()):
            live_regs(prog, summ)
            for e, f in prog.funcs.items():
                if getattr(f, "maybe_tone", False) and summ[e].args == {18, 19, 20, 21, 22, 23, 24}:
                    f.lib = match.Match(match.TONE, {})
            summ = summarise(prog)
        if match.untangle(prog, user_funcs):
            summ = summarise(prog)
        live_regs(prog, summ)
        user = user_funcs(prog)
        for e in extra:
            if e in prog.funcs:
                user.setdefault(e, prog.funcs[e])
                prog.funcs[e].handler = True
        ser = prog.syms.get(("D", "Serial"))

        def fold(e):
            if ser is not None and is_c(e):
                k = e.args[0] - ser
                for p, v in SERIAL_PTRS.items():
                    if k in (p, p + 1):
                        return const(v >> 8 * (k - p), 1)
            return None
        lifters = {}
        for e in user:
            if summ[e].args and not summ[e].params:
                summ[e].params = [(r,) for r in sorted(summ[e].args)]
        for _ in range(4):
            before = {e: list(summ[e].params) for e in user}
            for e in user:
                lf = Lifter(prog, prog.funcs[e], summ)
                lf.fold_load = fold
                lifters[e] = lf.lift()
                summ[e].params = [g for g in lf.params if set(g) <= summ[e].args]
            if before == {e: list(summ[e].params) for e in user}:
                break
        new = set()
        for lf in lifters.values():
            for b in lf.blocks.values():
                for s in b.stmts:
                    if s.kind == "call" and s.info and summ[s.info].lib:
                        ps = [p for p in summ[s.info].lib.params if "r" in p]
                        for p, v in zip(ps, s.a):
                            if p["t"] == "fn*" and is_c(v):
                                new.add(v.args[0] * 2)
        # attachInterrupt compiled in place: the core's handler calls whatever address the sketch has put into a variable
        prog.hooks = {}
        for v, e in prog.vecs.items():
            for s in (s for b in lifters[e].blocks.values() for s in b.stmts) if e in lifters and v in ("INT0", "INT1") else ():
                if s.kind == "icall":
                    at = next((x.a[0].args[0] for b in lifters[e].blocks.values() for x in b.stmts if x.res is s.a[0] and x.kind == "load" and is_c(x.a[0])), None)
                    if at:
                        prog.hooks[at] = e
        for lf in lifters.values() if prog.hooks else ():
            for b in lf.blocks.values():
                for s in b.stmts:
                    if s.kind == "store" and s.space == "ram" and is_c(s.a[0]) and s.a[0].args[0] in prog.hooks and is_c(s.a[1]) and 0x68 <= 2 * s.a[1].args[0] < len(prog.code):
                        new.add(2 * s.a[1].args[0])
        if new <= extra:
            return prog, summ, lifters
        extra |= new


def drop_init(lf):
    """The Arduino core's init() is compiled into main(); the rebuilt sketch gets its own copy."""
    for a in lf.rpo:
        b = lf.blocks[a]
        first = next((k for k, s in enumerate(b.stmts) if s.kind == "sei"), None)
        last = next((k for k, s in enumerate(b.stmts) if s.kind == "store" and s.space == "io" and is_c(s.a[0], 0xC1) and is_c(s.a[1], 0)), None)
        if first is not None and last is not None and first < last:
            b.stmts = b.stmts[:first] + b.stmts[last + 1:]
            return
        if first is not None:
            break
    raise Unsupported("main() does not start with the Arduino core's init(), so this is not an Arduino sketch built the usual way")


def drop_ctor_noise(G, lf):
    for b in lf.blocks.values():
        b.stmts = [s for s in b.stmts if not (s.kind == "store" and is_c(s.a[0]) and G.lib_region(s.a[0].args[0]))]


class Printer:
    def __init__(self, fn):
        self.fn = fn
        self.labels = set()

    def lines(self, t, ind):
        out = []
        pad = "  " * ind
        fn = self.fn
        i = 0
        while i < len(t):
            x = t[i]
            k = x[0]
            if k == "block":
                out += [pad + l for l in fn.text[x[1]]]
            elif k == "edge":
                out += [pad + l for l in fn.edges.get((x[1], x[2]), [])]
            elif k == "label":
                self.labels.add(x[1])
                out.append(f"{pad[:-1]}L{x[1]:x}: ;")
            elif k == "goto":
                out.append(f"{pad}goto L{x[1]:x};")
            elif k == "return_":
                out.append(pad + "return;")
            elif k in ("break", "continue"):
                out.append(f"{pad}{k};")
            elif k == "return":
                v = fn.conds.get(x[1])
                b = fn.B[x[1]]
                if b.term[0] == "halt":
                    out.append(f"{pad}while (true) ;")
                elif v is not None:
                    out.append(f"{pad}return {v};")
                elif i < len(t) - 1 or ind > 1:
                    out.append(f"{pad}return;")
            elif k == "if":
                out += self.iff(x, ind)
            elif k == "loop":
                ls = self.loop(x, ind)
                e = next(n for n, l in enumerate(ls) if n and l.startswith(pad + "}") or l.endswith(" ;"))
                out = for_form(out, ls[:e + 1], pad) + ls[e + 1:]
            elif k == "switch":
                out.append(f"{pad}switch ({fn.conds[x[1]]}) {{")
                for vs, body in x[2]:
                    for v in vs:
                        out.append(f"{pad}  case {v}:")
                    out += self.lines(body, ind + 2)
                    if not ends(body):
                        out.append(f"{pad}    break;")
                out.append(pad + "}")
            i += 1
        return out

    def cond(self, c, pos=True):
        a, n = self.fn.conds[c[1]]
        return a if pos == c[2] else n

    def empty(self, t):
        return not self.lines(t, 2)

    def iff(self, x, ind):
        pad = "  " * ind
        a, b = x[2], x[3]
        c = self.cond(x[1])
        if self.empty(a):
            if self.empty(b):
                return []
            a, b, c = b, [], self.cond(x[1], False)
        while self.empty(b):        # if (x) { if (y) { ... } }
            k = [i for i, y in enumerate(a) if y[0] not in ("block", "edge") or self.lines([y], 2)]
            if len(k) != 1 or a[k[0]][0] != "if" or not (self.empty(a[k[0]][3]) or self.empty(a[k[0]][2])):
                break
            y = a[k[0]]
            if self.empty(y[2]):
                a, d = y[3], self.cond(y[1], False)
            else:
                a, d = y[2], self.cond(y[1])
            w = lambda t: f"({t})" if re.search(r" (\?|\|\|) ", t) else t
            c = f"{w(c)} && {w(d)}"
        out = [f"{pad}if ({c}) {{"] + self.lines(a, ind + 1)
        if not self.empty(b):
            inner = self.lines(b, ind + 1)
            if len(b) and b[-1][0] == "if" and self.empty(b[:-1]):
                sub = self.lines(b, ind)
                if sub[0].startswith(f"{pad}if (") and sub[-1] == pad + "}" and only_one(sub, pad):
                    return out + [f"{pad}}} else {sub[0].strip()}"] + sub[1:]
            out += [pad + "} else {"] + inner
        return out + [pad + "}"]

    def loop(self, x, ind):
        pad = "  " * ind
        body = x[1]
        # while (cond): the test comes first
        i = 0
        while i < len(body) and body[i][0] in ("block", "edge") and self.empty(body[i:i + 1]):
            i += 1
        if i < len(body) and body[i][0] == "if":
            y = body[i]
            for brk, keep, pos in ((y[2], y[3], False), (y[3], y[2], True)):
                rest = keep + body[i + 1:]
                if brk and brk[-1][0] == "break" and self.leaves(brk[:-1], rest):
                    return self.close(f"{pad}while ({self.cond(y[1], pos)})", rest, ind) + self.lines(brk[:-1], ind)
        # do while: the test comes last
        j = len(body)
        while j and body[j - 1][0] in ("edge",) and self.empty(body[j - 1:j]):
            j -= 1
        if j and body[j - 1][0] == "if":
            y = body[j - 1]
            for brk, keep, pos in ((y[2], y[3], False), (y[3], y[2], True)):
                if brk and brk[-1][0] == "break" and self.leaves(brk[:-1], body[:j - 1]) and (self.empty(keep) or keep and keep[-1][0] == "continue" and self.empty(keep[:-1])) and not self.has_continue(body[:j - 1]):
                    inner = self.lines(body[:j - 1], ind + 1)
                    return [f"{pad}do {{"] + inner + [f"{pad}}} while ({self.cond(y[1], pos)});"] + self.lines(brk[:-1], ind)
        return self.close(f"{pad}while (true)", body, ind)

    def leaves(self, way, rest):
        """Can what happens on the way out be written after the loop?"""
        return self.empty(way) or all(x[0] in ("edge", "block") for x in way) and not has_break(rest)

    def has_continue(self, t):
        for x in t:
            if x[0] == "continue":
                return True
            if x[0] == "if" and (self.has_continue(x[2]) or self.has_continue(x[3])):
                return True
            if x[0] == "switch" and any(self.has_continue(b) for _, b in x[2]):
                return True
        return False

    def close(self, head, body, ind):
        while body and body[-1][0] == "continue":
            body = body[:-1]
        l = self.lines(body, ind + 1)
        if not l:
            return [head + " ;"]
        return [head + " {"] + l + ["  " * ind + "}"]


def for_form(out, ls, pad):
    """Write a counting loop the usual way."""
    if len(ls) < 3 or any(l.strip() == "continue;" for l in ls):
        return out + ls
    step = re.fullmatch(r"\s+(\w+)(\+\+|--| [-+]= \d+);", ls[-2])
    if not step or not ls[-2].startswith(pad + "  ") or ls[-2][len(pad) + 2] == " ":
        return out + ls
    x = step[1]
    k = len(out) - 1
    while k >= 0 and re.fullmatch(rf"{re.escape(pad)}\w+ = [^()]*;", out[k]) and not re.search(rf"\b{x}\b", out[k]):
        k -= 1
    m = re.fullmatch(rf"{re.escape(pad)}{x} = ([^=]+);", out[k]) if k >= 0 else None
    if not m:
        return out + ls
    end = re.fullmatch(rf"{re.escape(pad)}}} while \({x} != (-?\d+)\);", ls[-1])
    head = re.fullmatch(rf"{re.escape(pad)}while \(({x} .*|[^{{}}]*\b{x}\b[^{{}}]*)\) {{", ls[0])
    if end and ls[0] == pad + "do {" and re.fullmatch(r"-?\d+", m[1]):
        a, n = int(m[1]), int(end[1])
        d = {"++": 1, "--": -1}.get(step[2]) or int(step[2].split()[1]) * (1 if "+" in step[2] else -1)
        if (n - a) * d <= 0 or (n - a) % d:
            return out + ls
        cond = f"{x} {'<' if d > 0 else '>'} {n}"
    elif head and ls[-1] == pad + "}":
        cond = head[1]
    else:
        return out + ls
    return out[:k] + out[k + 1:] + [f"{pad}for ({x} = {m[1]}; {cond}; {x}{step[2]}) {{"] + ls[1:-2] + [pad + "}"]


def own_counters(ls, d, taken=()):
    """A variable that only lives inside for loops is declared there, as i, j or k."""
    used = set(taken)
    for x in list(d):
        if "[" in x:
            continue
        spans, k = [], 0
        while k < len(ls):
            m = re.match(rf"(\s*)for \({x} = ", ls[k])
            if m:
                e = next(i for i in range(k + 1, len(ls)) if ls[i] == m[1] + "}")
                spans.append((k, e))
                k = e
            k += 1
        hits = [k for k, l in enumerate(ls) if re.search(rf"\b{x}\b", l)]
        if not spans or any(not any(a <= h <= e for a, e in spans) for h in hits):
            continue
        near = set()
        for a, e in spans:
            for l in ls[a:e + 1]:
                near |= set(re.findall(r"\b[ijkmnpq]\b", l))
            for i in range(a):      # loops around this one
                m = re.match(r"(\s*)for \((?:\w+ )*([ijkmnpq]) = ", ls[i])
                if m and next(q for q in range(i + 1, len(ls)) if ls[q] == m[1] + "}") > a:
                    near.add(m[2])
        n = next((c for c in "ijkmnpq" if c not in near), None)
        if n is None:
            continue
        for a, e in spans:
            for i in range(a, e + 1):
                ls[i] = re.sub(rf"\b{x}\b", n, ls[i])
            ls[a] = ls[a].replace(f"for ({n} = ", f"for ({d[x]} {n} = ", 1)
        del d[x]
    return ls


def only_one(ls, pad):
    """Is this a single if statement (possibly with else), with nothing after it?"""
    return sum(1 for l in ls if l.startswith(pad) and not l.startswith(pad + " ") and l.strip() == "}") == 1


def split_main(t):
    """main() = setup code, then an endless loop that is loop()."""
    pre = []
    for i, x in enumerate(t):
        if x[0] == "loop" and not has_break(x[1]):
            # what stands behind an endless loop is only reached by a jump, so it belongs to setup()
            return (pre + [("goto", x[2])] + t[i + 1:] if t[i + 1:] else pre), x
        pre.append(x)
    return t, None


def loop_returns(t, head):
    """Inside loop(), going round again is a return; at the very end it needs no words."""
    return drop_tail(returns(t, head, True))


def returns(t, head, top):
    out = []
    for x in t:
        if x[0] == "continue" and top or x[0] == "goto" and x[1] == head:
            out.append(("return_",))
        elif x[0] == "if":
            out.append(("if", x[1], returns(x[2], head, top), returns(x[3], head, top)))
        elif x[0] == "switch":
            out.append(("switch", x[1], [(v, returns(b, head, top)) for v, b in x[2]]))
        elif x[0] == "loop":
            out.append(("loop", returns(x[1], head, False), x[2]))
        else:
            out.append(x)
    return out


def drop_tail(t):
    t = list(t)
    while t and t[-1][0] == "return_":
        t.pop()
    if t and t[-1][0] == "if":
        x = t[-1]
        t[-1] = ("if", x[1], drop_tail(x[2]), drop_tail(x[3]))
    return t


def word_in(n, ls):
    p = re.compile(rf"\b{n}\b")
    return any(p.search(l) for l in ls)


class Lost(Exception):
    """A rewrite dropped something that was still needed."""


def undefined(lf):
    """A value that is used but that no statement produces, if there is one."""
    have, want = set(), set()
    for a, b in lf.blocks.items():
        have |= {raw("phi", len(g), a, g) for g in b.phis} | {s.res for s in b.stmts if s.res is not None}
        want |= {x for s in b.stmts for x in s.a if isinstance(x, E)} | {x for v in b.phis.values() for x in v.values()}
        if b.term[0] in ("br", "sw"):
            want.add(b.term[1])
        if b.term[0] == "ret":
            want |= {lf.out[a]["r"][r] for r in lf.f.rets}
    for x in want:
        for d in (x, *x.deps):
            if (d.op == "res" or d.op == "phi" and len(d.args) == 2) and d not in have:
                return d
    return None


def generate(prog, summ, lifters, flat=False, idioms=True):
    G = Gen(prog, summ, lifters, flat)
    G.stores, G.istores, G.literals, G.ptrset = set(), set(), set(), set()
    G.vars = []
    if idioms:
        from .idioms import apply
        apply(G)
        for x, e in prog.hooks.items():       # the core brings this handler along with attachInterrupt()
            if not any(is_c(a) and a.args[0] == x for q, lf in lifters.items() if q != e for b in lf.blocks.values() for s in b.stmts if s.space == "ram" for a in s.a[:1]):
                del lifters[e]
    if getattr(G, "toned", False):
        own = {a + d for (k, n), a in prog.syms.items() if n in ("_ZL9tone_pins", "timer2_toggle_count", "timer2_pin_port", "timer2_pin_mask") for d in range(4 if "count" in n else 1)}
        for e in list(lifters):         # with tone() back in one piece, its interrupt handler and noTone() are the core's again
            f = prog.funcs[e]
            if f.isr == "TIMER2_COMPA" and f.name == "__vector_7":
                del lifters[e]
            elif f.name == "_Z6noToneh" and summ[e].params == [(24,)]:
                f.lib = summ[e].lib = match.Match({"name": f.name, "toks": [], "size": 0, "ret": ["void", 0], "params": [{"n": "_pin", "t": "unsigned char", "w": 1, "r": [24]}]}, {})
                del lifters[e]
        if any(is_c(a) and a.args[0] in own for lf in lifters.values() for b in lf.blocks.values() for s in b.stmts if s.space == "ram" for a in s.a[:1]):
            raise Lost("part of tone() is still spread over the sketch")
    for e, lf in lifters.items():
        missing = undefined(lf)
        if missing:
            raise Lost(f"value {missing} in the function at {e:#x} comes from nowhere")
    fns = {e: Fn(G, e) for e in lifters}
    # what interrupt handlers write has to be volatile
    isr = set()
    todo = [e for e in lifters if prog.funcs[e].isr or getattr(prog.funcs[e], "handler", False)]
    while todo:
        e = todo.pop()
        if e in isr or e not in lifters:
            continue
        isr.add(e)
        todo += list(prog.funcs[e].calls)
    for e, fn in fns.items():
        fn.isr_side = e in isr
        fn.types()
    for c, n in G.reaches:
        G.reach[G.cell(c)] = max(n, G.reach.get(G.cell(c), 0))
    for _ in range(12):
        if not any([fn.ptr_flow() for fn in fns.values()]):
            break
    G.device(const(0, 2))
    for t, at in G.device_at.items():       # an object's own write() shows how big the object is
        for a in at:
            G.extent[a] = max(G.extent.get(a, 0), G.reach.get(G.cell(("p", prog.vtables[t], (24, 25))), 0))
    G.isrvars |= {a for a in G.isrreads if any(x <= a < x + w for x, w in G.stores) or a in G.istores}     # what they read, too
    G.ptrset = {G.cell(c) for c in G.ptrcells}
    G.layout()
    for v in G.vars:
        v.append(any(v[0] <= a < v[1] for a in G.isrvars))
    bodies = {}
    main_txt = None
    protos, shared = [], []
    for e, fn in fns.items():
        fn.settle()
        t = fn.tree()
        pr = Printer(fn)
        d = fn.decls()
        if fn.uses_frame:
            d["frame[%d]" % fn.frame["size"]] = "uint8_t"
        if e == prog.main:
            pre, lp = split_main(t)
            if lp:
                pre = drop_tail(returns(pre, lp[2], False))      # on to loop() means leaving setup()
            sl = pr.lines(pre, 1)
            ll = []
            if lp:
                body = loop_returns(lp[1], lp[2])
                ll = Printer(fn).lines(body, 1)
            both, sd, ld = [], [], []
            heads = {fn.name(q) for q in fn.livephi if lp and q.args[0] == lp[2]}
            for n, ty in d.items():
                b = n.split("[")[0]
                s_, l_ = word_in(b, sl), word_in(b, ll)
                if l_ and (s_ or b in heads or b == "frame"):
                    both.append((n, ty))
                elif s_:
                    sd.append((n, ty))
                elif l_:
                    ld.append((n, ty))
            for n, ty in both:
                b = n.split("[")[0]
                new = f"kept_{b}"
                sl = [re.sub(rf"\b{b}\b", new, l) for l in sl]
                ll = [re.sub(rf"\b{b}\b", new, l) for l in ll]
                shared.append(f"{ty} {new}{n[len(b):]};")
            sd, ld = dict(sd), dict(ld)
            sl, ll = own_counters(sl, sd), own_counters(ll, ld)
            sd, ld = list(sd.items()), list(ld.items())
            main_txt = (decl_lines(sd) + sl, decl_lines(ld) + ll)
        elif e in prog.ctors:
            ls = pr.lines(t, 1)
            ls = [l for l in ls if l.strip() != "return;"]
            bodies[e] = ("ctor", decl_lines(d.items()) + ls)
        else:
            ls = pr.lines(t, 1)
            d = {n: ty for n, ty in d.items() if word_in(n.split("[")[0], ls)}
            ls = own_counters(ls, d)
            if prog.funcs[e].isr:
                head = f"ISR({prog.funcs[e].isr}_vect)"
            else:
                ps = []
                for i, g in enumerate(summ[e].params):
                    ps.append(f"{CT[G.sign(('p', e, g), len(g)), len(g)]} arg{len(fn.l.params) - fn.l.params.index(g)}")
                rt = CT[G.sign(("r", e), len(prog.funcs[e].rets)), len(prog.funcs[e].rets)] if prog.funcs[e].rets else "void"
                head = f"{rt} {G.fnames[e]}({', '.join(ps[::-1])})"
                protos.append(head + ";")
            bodies[e] = (head, decl_lines(d.items()) + ls)
    devs = []
    for a, name in G.devices.items():
        e = prog.vtables[a]
        ps = {(24, 25): "DEVICE", (24,): "(byte)DEVICE", (22,): "c"}
        obj = next(iter(G.device_at[a]), 0)
        args = [ps.get(g, "0").replace("DEVICE", "(uint16_t)" + (f"&memory[{obj - 256}]" if G.flat else G.address_text(obj, None))) for g in summ[e].params]
        args.reverse()
        devs += [f"class {name[0].upper() + name[1:]} : public Print {{", "public:", "  using Print::write;", f"  size_t write(uint8_t c) {{ return {G.fnames[e]}({', '.join(args)}); }}", f"}} {name};"]
    # keep only functions that something still calls
    while True:
        ls = main_txt[0] + main_txt[1] + [l for h, b in bodies.values() for l in b] + devs
        dead = [e for e, (h, b) in bodies.items() if h != "ctor" and not h.startswith("ISR(")
                and not word_in(G.fnames[e], main_txt[0] + main_txt[1] + [l for q, (h2, b2) in bodies.items() if q != e for l in b2] + devs)]
        if not dead:
            break
        for e in dead:
            h = bodies.pop(e)[0]
            protos.remove(h + ";")
    return assemble(G, prog, bodies, main_txt, protos, shared, devs)


def decl_lines(d):
    by = {}
    for n, t in d:
        by.setdefault(t, []).append(n)
    return [f"  {t} {', '.join(sorted(ns, key=lambda n: (len(n), n)))};" for t, ns in by.items()]


def assemble(G, prog, bodies, main_txt, protos, shared, devs):
    P = prog
    code = []
    # raw memory is read in whatever size the machine code used; the compiler must not assume otherwise
    mem = lambda ls: [re.sub(r"\((volatile )?u?int(16|32)_t \*\)", lambda m: f"({m[1] or ''}mem{m[2]} *)", l) for l in ls]
    main_txt = (mem(main_txt[0]), mem(main_txt[1]))
    bodies = {e: (h, mem(b)) for e, (h, b) in bodies.items()}
    all_lines = [l for _, b in bodies.values() for l in b] + main_txt[0] + main_txt[1] + devs
    decl = []
    if G.flat:
        n = P.ram_end - 0x100
        vals = [P.ram_init.get(0x100 + i, 0) for i in range(n)]
        while vals and not vals[-1]:
            vals.pop()
        decl.append(f"uint8_t memory[{max(n, 1)}] __attribute__((aligned(1)))" + (" = {" + ", ".join(map(str, vals)) + "}" if vals else "") + ";")
    refs, late, first = [], [], list(decl)
    while True:
        known = set(refs)
        decl, late = list(first), []
        for v in G.vars if not G.flat else []:
            a, e, kind, w, name, cls, vol = v
            if not word_in(name, all_lines) and name not in refs:
                continue
            nref = len(refs)
            put = lambda t: (decl if len(refs) == nref else late).append(t)     # what points at others comes after them
            init = [P.ram_init.get(x, 0) for x in range(a, e)]
            q = "volatile " if vol else ""
            if kind == "obj":
                put(f"{cls} {name};")
                continue
            s = G.sign(("g", a, w) if kind == "var" else ("ga", a, w), w)
            items = [int.from_bytes(bytes(init[i:i + w]), "little") for i in range(0, e - a, w)]
            isp = w == 2 and G.cell(("g", a, w) if kind == "var" else ("ga", a, w)) in G.ptrset

            def show(x):
                t = G.address_text(x, None) if isp and G.in_ram(x) else None
                if t:
                    m = re.fullmatch(r"[&(]*(?:\(uint8_t \*\))?&?(\w+).*", t)
                    refs.append(m[1] if m else "")
                    return f"(uint16_t){t}"
                return lit(x, s, w)
            if kind == "var":
                put(f"{q}{CT[s, w]} {name}" + (f" = {show(items[0])}" if items[0] else "") + ";")
            else:
                txt = G.const_text(a) if w == 1 else None
                ro = not G.written(a, e - a) and not vol
                ty = CT[s, w]
                if txt and any(init) and len(init) <= len(eval_len(txt)) + 1 + 2:
                    put(f"{q}char {name}[{e - a}] = {txt};" if True else "")
                else:
                    while items and not items[-1]:
                        items.pop()
                    put(f"{q}{ty} {name}[{(e - a) // w}]" + (" = {" + ", ".join(map(show, items)) + "}" if items else "") + ";")
        if set(refs) == known:
            break
    decl += late
    tabs = []
    keys = sorted(G.flash)
    lim = min(P.crt)
    for i, a in enumerate(keys):
        end = min([k for k in keys if k > a] + [lim if a < lim else a + 256])
        data = P.code[a:end]
        tabs.append(f"const uint8_t table_{a:x}[] PROGMEM = {{{', '.join(map(str, data))}}};")
    ext = ['extern "C" uint32_t countPulseASM(volatile uint8_t *port, uint8_t bit, uint8_t stateMask, unsigned long maxloops);'] if word_in("countPulseASM", all_lines) else []
    ext += [f"extern volatile unsigned long {n};" for n in ("timer0_millis", "timer0_overflow_count") if n in G.helpers and word_in(n, all_lines)]
    if G.syms.get("timer0_overflow_count") is None:
        pass
    helpers = [f"typedef uint{n}_t __attribute__((may_alias)) mem{n};      // {n // 8} bytes anywhere in memory" for n in (16, 32) if any(f"mem{n} *" in l for l in all_lines)]
    if any("floatToBits" in l or "bitsToFloat" in l for l in all_lines):
        helpers += ["static inline float bitsToFloat(uint32_t x) { float f; memcpy(&f, &x, 4); return f; }",
                    "static inline uint32_t floatToBits(float f) { uint32_t x; memcpy(&x, &f, 4); return x; }"]
    if any("compareFloats" in l for l in all_lines):
        helpers.append("static inline int8_t compareFloats(float a, float b, bool g) { return a < b ? -1 : a == b ? 0 : a > b ? 1 : g ? -1 : 1; }")
    incs = [h for h, k in (("EEPROM", "EEPROM."), ("SPI", "SPI."), ("Wire", "Wire.")) if any(k in l for l in all_lines)]
    if any("new (" in l for l in all_lines):
        incs.append("new")
    if any("_delay_" in l for l in all_lines):
        incs.append("util/delay")
    out = [f"#include <{h}{'' if h == 'new' else '.h'}>" for h in incs]
    for grp in (ext, tabs, decl + shared, helpers, protos, devs):
        if grp:
            out += ([""] if out else []) + grp
    ctor = [l for h, b in bodies.values() if h == "ctor" for l in b]
    setup, loop = main_txt
    if ctor:
        out += ["", "// Sets up global objects. The chip runs this before setup().", "void __attribute__((constructor)) prepareGlobals() {"] + ctor + ["}"]
    out += ["", "void setup() {"] + setup + ["}", "", "void loop() {"] + loop + ["}"]
    for h, b in bodies.values():
        if h != "ctor":
            out += ["", h + " {"] + b + ["}"]
    text = "\n".join(out) + "\n"
    return re.sub(r"^( *)([\w.]+)\.print\((.*)\);\n\1\2\.println\(\);$", r"\1\2.println(\3);", text, flags=re.M)


def eval_len(t):
    return re.sub(r"\\.", "x", t[1:-1])


def lit(x, s, w):
    if s == "f":
        import struct
        f = struct.unpack("<f", struct.pack("<I", x))[0]
        return f"{f:.9g}" if f == f else "NAN"
    if s == "s" and x >> (8 * w - 1):
        x -= 1 << 8 * w
    return str(x) + ("L" if w == 4 and abs(x) > 32767 else "" if s == "s" or w == 1 or x < 32768 else "U") if x != -2 ** 31 else "(-2147483647L - 1)"


def decompile(code, flat=False, idioms=True):
    prog, summ, lifters = analyse(code)
    drop_init(lifters[prog.main])
    ser = prog.syms.get(("D", "Serial"))
    if ser is not None:
        for c in [*prog.ctors, prog.main]:      # the core sets Serial up by itself
            for b in lifters[c].blocks.values() if c in lifters else ():
                if any(s.kind == "store" and is_c(s.a[0], 0xC1) for s in b.stmts):
                    continue
                b.stmts = [s for s in b.stmts if not (s.kind == "store" and is_c(s.a[0]) and ser <= s.a[0].args[0] < ser + 0x9D)]
    return generate(prog, summ, lifters, flat, idioms)


def decompile_hex(text, **k):
    return decompile(read_hex(text), **k)
