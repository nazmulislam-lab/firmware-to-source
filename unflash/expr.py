"""Expression nodes. Every node is interned, so equal expressions are the same object, and has a width in bytes
(0 for a truth value). The constructors simplify as they build; every rule here must hold for all inputs."""

_tab = {}


class E:
    __slots__ = ("op", "w", "args", "deps", "size")

    def __repr__(self):
        a = ",".join(repr(x) if isinstance(x, E) else (hex(x) if isinstance(x, int) and self.op == "const" else str(x)) for x in self.args)
        return f"{self.op}{self.w}({a})"


LEAF = ("phi", "res")


def raw(op, w, *args):
    k = (op, w, args)
    e = _tab.get(k)
    if e is None:
        e = E()
        e.op, e.w, e.args = op, w, args
        d = {e} if op in LEAF else set()
        n = 1
        for a in args:
            if isinstance(a, E):
                d |= a.deps
                n += a.size
        e.deps, e.size = frozenset(d), n
        _tab[k] = e
    return e


def mask(w):
    return (1 << 8 * w) - 1


def const(v, w):
    return raw("const", w, v & mask(w) if w else int(bool(v)))


def is_c(e, v=None):
    return e.op == "const" and (v is None or e.args[0] == v)


def sval(e):
    v = e.args[0]
    return v - (1 << 8 * e.w) if v >> (8 * e.w - 1) else v


COMM = {"add", "and", "or", "xor", "mul", "eq", "ne"}
NOT = {"eq": "ne", "ne": "eq", "ult": "uge", "uge": "ult", "slt": "sge", "sge": "slt", "feq": "fne", "fne": "feq",
       "flt": "fnlt", "fnlt": "flt", "fle": "fnle", "fnle": "fle", "fgt": "fngt", "fngt": "fgt", "fge": "fnge", "fnge": "fge"}


def _fold(op, w, a, b):
    m, sa, sb = mask(w), None, None
    if op in ("sdiv", "smod", "sar"):
        sa, sb = sval(raw("const", w, a)), sval(raw("const", w, b))
    if op == "add": return a + b & m
    if op == "sub": return a - b & m
    if op == "and": return a & b
    if op == "or": return a | b
    if op == "xor": return a ^ b
    if op == "mul": return a * b & m
    if op == "shl": return a << b & m if b < 8 * w else 0
    if op == "shr": return a >> b
    if op == "sar": return sa >> min(b, 63) & m
    if op == "udiv": return a // b if b else None
    if op == "umod": return a % b if b else None
    if op == "sdiv": return int(abs(sa) // abs(sb) * (1 if (sa < 0) == (sb < 0) else -1)) & m if sb else None
    if op == "smod": return int(abs(sa) % abs(sb) * (-1 if sa < 0 else 1)) & m if sb else None
    return None


def mk(op, w, *a):
    """Build a node and simplify it."""
    if op == "const":
        return const(a[0], w)
    if op == "byte":
        return byte(*a)
    if op == "cat":
        return cat(list(a))
    if op == "lo":
        return lo(a[0], w)
    if op == "zext":
        return zext(a[0], w)
    if op == "sext":
        return sext(a[0], w)
    if op in NOT:
        return cmp(op, *a)
    if op == "not":
        x = a[0]
        if x.op == "not":
            return x.args[0]
        if is_c(x):
            return raw("const", 0, 1 - x.args[0])
        if x.op in NOT:
            return cmp(NOT[x.op], *x.args)
        return raw("not", 0, x)
    if len(a) == 2 and op in ("add", "sub", "and", "or", "xor", "mul", "shl", "shr", "sar", "udiv", "umod", "sdiv", "smod"):
        x, y = a
        if op in COMM and is_c(x) and not is_c(y):
            x, y = y, x
        if is_c(x) and is_c(y):
            v = _fold(op, w, x.args[0], y.args[0])
            if v is not None:
                return const(v, w)
        if op == "sub" and is_c(y):
            return mk("add", w, x, const(-y.args[0], w))
        if op == "sub" and is_c(x, 0):
            return mk("neg", w, y)
        if op == "sub" and x is y:
            return const(0, w)
        if op == "add" and y.op == "neg":
            return mk("sub", w, x, y.args[0])
        if op == "add" and x.op == "neg":
            return mk("sub", w, y, x.args[0])
        if is_c(y, 0):
            if op in ("add", "or", "xor", "shl", "shr", "sar"):
                return x
            if op in ("and", "mul"):
                return y
        if is_c(y, mask(w)):
            if op == "and":
                return x
            if op == "or":
                return y
            if op == "xor":
                return mk("com", w, x)
        if op == "mul" and is_c(y, 1) or op in ("udiv", "sdiv") and is_c(y, 1):
            return x
        if op in ("and", "or") and x is y:
            return x
        if op == "xor" and x is y:
            return const(0, w)
        if is_c(y) and x.op == op and op in ("add", "and", "or", "xor", "mul") and is_c(x.args[1]):
            return mk(op, w, x.args[0], const(_fold(op, w, x.args[1].args[0], y.args[0]), w))
        if op in ("shl", "shr", "sar") and is_c(y):
            n = y.args[0]
            if x.op == op and is_c(x.args[1]):
                n += x.args[1].args[0]
                if op == "sar":
                    n = min(n, 8 * w - 1)
                if n >= 8 * w:
                    return const(0, w)
                return raw(op, w, x.args[0], const(n, 1))
            y = const(n, 1)
        if op == "add" and x is y:
            return mk("shl", w, x, const(1, 1))
        if op == "and" and x.op == "swap" and is_c(y):
            if y.args[0] & 0x0F == 0:
                return mk("and", 1, mk("shl", 1, x.args[0], const(4, 1)), y) if y.args[0] != 0xF0 else mk("shl", 1, x.args[0], const(4, 1))
            if y.args[0] & 0xF0 == 0:
                return mk("and", 1, mk("shr", 1, x.args[0], const(4, 1)), y) if y.args[0] != 0x0F else mk("shr", 1, x.args[0], const(4, 1))
        if op == "xor":  # (a ^ b) ^ b
            for p, q in ((x, y), (y, x)):
                if p.op == "xor" and q in p.args:
                    return p.args[1] if p.args[0] is q else p.args[0]
        if op == "and" and is_c(y) and x.op == "zext" and y.args[0] & mask(x.args[0].w) == mask(x.args[0].w):
            return x
        if op == "or" and x.op == "b2i" and y.op == "b2i":
            pass
        return raw(op, w, x, y)
    if op == "neg":
        x = a[0]
        if is_c(x):
            return const(-x.args[0], w)
        if x.op == "neg":
            return x.args[0]
        if x.op == "sub":
            return mk("sub", w, x.args[1], x.args[0])
    if op == "com":
        x = a[0]
        if is_c(x):
            return const(~x.args[0], w)
        if x.op == "com":
            return x.args[0]
    if op == "swap":
        x = a[0]
        if is_c(x):
            return const(x.args[0] << 4 | x.args[0] >> 4, 1)
        if x.op == "swap":
            return x.args[0]
    if op == "sfill":
        return sfill(a[0])
    if op == "b2i":
        if is_c(a[0]):
            return const(a[0].args[0], w)
    if op == "band" or op == "bor":
        x, y = a
        for p, q in ((x, y), (y, x)):
            if is_c(p):
                return (q if p.args[0] else p) if op == "band" else (p if p.args[0] else q)
    return raw(op, w, *a)


def byte(x, i):
    if isinstance(x, E) and x.w == 1 and i == 0:
        return x
    if x.op == "const":
        return const(x.args[0] >> 8 * i, 1)
    if x.op == "cat":
        return x.args[i]
    if x.op in ("zext", "sext", "lo"):
        y = x.args[0]
        if x.op == "lo" or i < y.w:
            return byte(y, i)
        if x.op == "zext":
            return const(0, 1)
        return const(255 if sval(y) < 0 else 0, 1) if y.op == "const" else sfill(y)
    if x.op in ("and", "or", "xor") and is_c(x.args[1]):
        k = x.args[1].args[0] >> 8 * i & 255
        neutral = 255 if x.op == "and" else 0
        if k == neutral:
            return byte(x.args[0], i)
        if x.op == "and" and k == 0:
            return const(0, 1)
        if x.op == "or" and k == 255:
            return const(255, 1)
        return mk(x.op, 1, byte(x.args[0], i), const(k, 1))
    if x.op == "shr" and is_c(x.args[1]) and x.args[1].args[0] % 8 == 0:
        j = i + x.args[1].args[0] // 8
        return byte(x.args[0], j) if j < x.w else const(0, 1)
    if x.op == "shl" and is_c(x.args[1]) and x.args[1].args[0] % 8 == 0:
        j = i - x.args[1].args[0] // 8
        return byte(x.args[0], j) if j >= 0 else const(0, 1)
    if x.op == "b2i":
        return raw("b2i", 1, x.args[0]) if i == 0 else const(0, 1)
    return raw("byte", 1, x, i)


def sfill(y):
    """A byte full of y's sign bit."""
    while y.op == "sext" or y.op == "byte" and y.args[1] == y.args[0].w - 1:
        y = y.args[0]
    if y.op == "const":
        return const(255 if sval(y) < 0 else 0, 1)
    if y.op == "sfill":
        return y
    return raw("sfill", 1, y)


def lo(x, w):
    if w == x.w:
        return x
    if w == 1:
        return byte(x, 0)
    if x.op == "const":
        return const(x.args[0], w)
    if x.op in ("zext", "sext", "lo"):
        y = x.args[0]
        if y.w == w:
            return y
        if y.w > w:
            return lo(y, w)
        return mk(x.op, w, y)
    if x.op == "cat":
        return cat(list(x.args[:w]))
    if x.op in ("add", "sub", "mul", "and", "or", "xor", "neg", "com"):
        return mk(x.op, w, *[lo(y, w) for y in x.args])
    return raw("lo", w, x)


def zext(x, w):
    if x.w == w:
        return x
    if x.op == "const":
        return const(x.args[0], w)
    if x.op == "zext":
        return zext(x.args[0], w)
    if x.op == "b2i":
        return raw("b2i", w, x.args[0])
    return raw("zext", w, x)


def sext(x, w):
    if x.w == w:
        return x
    if x.op == "const":
        return const(sval(x), w)
    if x.op == "sext":
        return sext(x.args[0], w)
    if x.op == "zext":
        return zext(x.args[0], w)
    return raw("sext", w, x)


def _part(b):
    """b as (source, index, op, constant) when it is a byte of something, maybe combined with a constant."""
    if b.op in ("and", "or", "xor") and is_c(b.args[1]):
        s = _part(b.args[0])
        if s and s[2] is None:
            return s[0], s[1], b.op, b.args[1].args[0]
        return None
    if b.op == "byte":
        return b.args[0], b.args[1], None, None
    return None


def cat(bs):
    n = len(bs)
    if n == 1:
        return bs[0]
    if any(b.w != 1 for b in bs):
        flat = []
        for b in bs:
            flat += [byte(b, i) for i in range(b.w)]
        return cat(flat)
    if all(is_c(b) for b in bs):
        return const(sum(b.args[0] << 8 * i for i, b in enumerate(bs)), n)
    if is_c(bs[-1], 0):
        k = n
        while is_c(bs[k - 1], 0):
            k -= 1
        return zext(cat(bs[:k]), n)
    if bs[-1].op == "sfill":
        k = n
        while k and bs[k - 1] is bs[-1]:
            k -= 1
        s = bs[-1].args[0]
        if k and (cat(bs[:k]) is s or bs[k - 1] is s):
            return sext(cat(bs[:k]), n)
        if k and bs[k - 1] is byte(s, s.w - 1):
            return sext(cat(bs[:k]), n)
    p = [_part(b) for b in bs]
    srcs = {(id(q[0]), q[1] - i) for i, q in enumerate(p) if q}
    if len(srcs) == 1 and any(p):
        q0 = next(q for q in p if q)
        x, d = q0[0], [q[1] - i for i, q in enumerate(p) if q][0]
        ops = {q[2] for q in p if q and q[2]}
        zero = [i for i, b in enumerate(bs) if is_c(b)]
        if d == 0 and len(ops) <= 1 and x.w >= n:
            o = next(iter(ops), None)
            if all(p):
                if o is None:
                    return lo(x, n)
                neutral = 255 if o == "and" else 0
                k = sum((q[3] if q[2] else neutral) << 8 * i for i, q in enumerate(p))
                return mk(o, n, lo(x, n), const(k, n))
            if o in (None, "and") and all(is_c(bs[i], 0) for i in zero) and all(p[i] or i in zero for i in range(n)):
                k = sum(((q[3] if q[2] else 255) if q else 0) << 8 * i for i, q in enumerate(p))
                return mk("and", n, lo(x, n), const(k, n))
        if d > 0 and all(p) and not ops and d + n <= x.w:
            return lo(mk("shr", x.w, x, const(8 * d, 1)), n)
    # the low bytes were worked out in fewer bits than the high ones
    ws = [b.args[0] for b in bs if b.op == "byte" and b.args[0].w >= n]
    if ws and bs[-1].op == "byte" and bs[-1].args == (ws[-1], n - 1):
        y = ws[-1]
        if all(b is byte(y, i) or i < 2 and b is byte(lo(y, 2), i) or not i and b is lo(y, 1) for i, b in enumerate(bs)):
            return lo(y, n)
    # the same operation on matching bytes of two values
    if len({b.op for b in bs}) == 1 and bs[0].op in ("and", "or", "xor") and not any(is_c(b.args[1]) for b in bs):
        for flip in range(2 ** (n - 1)):
            xs, ys = [], []
            for i, b in enumerate(bs):
                u, v = b.args if not i or not flip >> (i - 1) & 1 else b.args[::-1]
                xs.append(u)
                ys.append(v)
            X, Y = cat(xs), cat(ys)
            if X.op != "cat" and Y.op != "cat":
                return mk(bs[0].op, n, X, Y)
    if all(b.op == "com" for b in bs):
        X = cat([b.args[0] for b in bs])
        if X.op != "cat":
            return mk("com", n, X)
    # low bytes zero: a shift by whole bytes
    if is_c(bs[0], 0):
        k = 0
        while k < n and is_c(bs[k], 0):
            k += 1
        X = cat(bs[k:])
        if X.op != "cat":
            return mk("shl", n, zext(X, n), const(8 * k, 1))
    if n == 2:
        m = _mul16(bs[0], bs[1])
        if m is not None:
            return m
    return raw("cat", n, *bs)


def _terms(e):
    if e.op == "add":
        return _terms(e.args[0]) + _terms(e.args[1])
    return [e]


def _mul16(l, h):
    """Recognise the 8-bit pieces of a 16-bit product: lo = a0*b0, hi = hi(a0*b0) + a0*b1 + a1*b0."""
    if l.op == "mul" and l.w == 1:
        pq = l.args
    elif l.op == "byte" and l.args[1] == 0 and l.args[0].op == "mul" and l.args[0].w == 2:
        pq = [byte(z, 0) for z in l.args[0].args]
    else:
        return None
    a0, b0 = pq
    want = mk("mul", 2, zext(a0, 2), zext(b0, 2))
    ts = _terms(h)
    hi = [t for t in ts if t is byte(want, 1)]
    if len(hi) != 1:
        return None
    ts.remove(hi[0])
    pr = []
    for t in ts:
        if t.op == "mul" and t.w == 1:
            pr.append(t.args)
        elif t.op == "byte" and t.args[1] == 0 and t.args[0].op == "mul":
            pr.append(tuple(byte(z, 0) for z in t.args[0].args))
        elif t is a0 or t is b0:
            pr.append((t, const(1, 1)))
        else:
            return None
    a1 = b1 = const(0, 1)
    for u, v in pr:
        if u is a0 and v is not b0 and b1.op == "const" and not is_c(b0) or (u is a0 and is_c(v) and is_c(b0)):
            b1 = v
        elif v is a0 and b1.op == "const" and not is_c(b0):
            b1 = u
        elif u is b0:
            a1 = v
        elif v is b0:
            a1 = u
        else:
            return None
    if len(pr) > 2:
        return None
    return mk("mul", 2, cat([a0, a1]), cat([b0, b1]))


def _orbytes(e):
    if e.op == "or" and e.w == 1 and not is_c(e.args[1]):
        return _orbytes(e.args[0]) + _orbytes(e.args[1])
    return [e]


def cmp(op, a, b):
    w = a.w
    if op[0] == "f":
        return raw(op, 0, a, b)
    if is_c(a) and is_c(b):
        x, y = a.args[0], b.args[0]
        if op[0] == "s":
            x, y = sval(a), sval(b)
        return raw("const", 0, int({"eq": x == y, "ne": x != y, "ult": x < y, "uge": x >= y, "slt": x < y, "sge": x >= y}[op]))
    if op in ("eq", "ne") and is_c(a):
        a, b = b, a
    if op == "ult" and is_c(b, 0):
        return raw("const", 0, 0)
    if op == "uge" and is_c(b, 0):
        return raw("const", 0, 1)
    if op == "ult" and is_c(b, 1):
        return cmp("eq", a, const(0, w))
    if op == "uge" and is_c(b, 1):
        return cmp("ne", a, const(0, w))
    if a is b:
        return raw("const", 0, int(op in ("eq", "uge", "sge")))
    if op in ("eq", "ne"):
        if a.op == "b2i" and is_c(b):
            v = b.args[0]
            if v > 1:
                return raw("const", 0, int(op == "ne"))
            return a.args[0] if (v == 1) == (op == "eq") else mk("not", 0, a.args[0])
        if is_c(b, 0) and a.op == "or":
            bs = _orbytes(a)
            srcs = {b_.args[0] for b_ in bs if b_.op == "byte"}
            if len(bs) > 1 and len(srcs) == 1 and all(b_.op == "byte" for b_ in bs):
                x = srcs.pop()
                n = len(bs)
                if sorted(b_.args[1] for b_ in bs) == list(range(n)) and n in (2, 4):
                    return cmp(op, lo(x, n), const(0, n))
        if a.op in ("zext", "sext") and is_c(b):
            y = a.args[0]
            lowv = const(b.args[0], y.w)
            if mk(a.op, w, lowv) is b:
                return cmp(op, y, lowv)
            return raw("const", 0, int(op == "ne"))
        if a.op == "add" and is_c(a.args[1]) and is_c(b):
            return cmp(op, a.args[0], const(b.args[0] - a.args[1].args[0], w))
        if a.op == "sub" and is_c(b, 0):
            return cmp(op, *a.args)
        if a.op == "xor" and is_c(b, 0):
            return cmp(op, *a.args)
        if a.op == "and" and is_c(b, 0) and is_c(a.args[1], 1 << 8 * w - 1):     # the sign bit
            return cmp("slt" if op == "ne" else "sge", a.args[0], const(0, w))
    if op in ("ult", "uge") and a.op == "zext" and is_c(b):
        y = a.args[0]
        if b.args[0] > mask(y.w):
            return raw("const", 0, int(op == "ult"))
        return cmp(op, y, const(b.args[0], y.w))
    if op in ("slt", "sge") and a.op == "zext" and is_c(b):  # a is never negative
        if b.args[0] >> (8 * w - 1) or is_c(b, 0):
            return raw("const", 0, int(op == "sge"))
        return cmp("ult" if op == "slt" else "uge", a, b)
    if op in ("slt", "sge") and is_c(b, 0) and a.op == "sfill":
        return cmp(op, a.args[0], const(0, a.args[0].w))
    if op in ("slt", "sge") and is_c(b, 0) and a.op == "byte" and a.args[1] == a.args[0].w - 1:
        return cmp(op, a.args[0], const(0, a.args[0].w))
    if op in ("slt", "sge") and a.op == "sext" and is_c(b):
        y = a.args[0]
        lowv = const(b.args[0], y.w)
        if mk("sext", w, lowv) is b:
            return cmp(op, y, lowv)
    if op in ("ult", "uge", "eq", "ne") and a.op == b.op == "zext" and a.args[0].w == b.args[0].w:
        return cmp(op, a.args[0], b.args[0])
    return raw(op, 0, a, b)


def subst(e, f, memo=None):
    """Rebuild e with f(node) -> replacement or None applied from the leaves up."""
    memo = {} if memo is None else memo
    if e in memo:
        return memo[e]
    r = f(e)
    if r is None:
        if e.op in ("const",) or not any(isinstance(a, E) for a in e.args):
            r = e
        else:
            na = [subst(a, f, memo) if isinstance(a, E) else a for a in e.args]
            r = e if all(x is y for x, y in zip(na, e.args)) else mk(e.op, e.w, *na)
    memo[e] = r
    return r


def linear(e):
    """e as (base or None, constant offset)."""
    if e.op == "const":
        return None, e.args[0]
    if e.op == "add" and is_c(e.args[1]):
        return e.args[0], e.args[1].args[0]
    return e, 0


# --- evaluation, used by the tests to check every simplification against the plain meaning ---
def evaluate(e, env):
    if e in env:
        return env[e]
    a = [evaluate(x, env) if isinstance(x, E) else x for x in e.args]
    m = mask(e.w)
    s = lambda i: a[i] - (1 << 8 * e.args[i].w) if a[i] >> (8 * e.args[i].w - 1) else a[i]
    o = e.op
    if o == "const": r = a[0]
    elif o == "byte": r = a[0] >> 8 * a[1] & 255
    elif o == "lo": r = a[0] & m
    elif o == "zext": r = a[0]
    elif o == "sext": r = s(0) & m
    elif o == "sfill": r = 255 if s(0) < 0 else 0
    elif o == "cat":
        r = sum(x << 8 * i for i, x in enumerate(a))
    elif o == "neg": r = -a[0] & m
    elif o == "com": r = ~a[0] & m
    elif o == "swap": r = (a[0] << 4 | a[0] >> 4) & 255
    elif o == "b2i": r = a[0]
    elif o == "not": r = 1 - a[0]
    elif o == "band": r = a[0] & a[1]
    elif o == "bor": r = a[0] | a[1]
    elif o in ("eq", "ne", "ult", "uge", "slt", "sge"):
        x, y = (s(0), s(1)) if o[0] == "s" else a
        r = int({"eq": x == y, "ne": x != y, "ult": x < y, "uge": x >= y, "slt": x < y, "sge": x >= y}[o])
    else:
        r = _fold(o, e.w, a[0], a[1])
    return r
