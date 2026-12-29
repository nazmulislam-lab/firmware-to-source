"""Every simplification must keep the meaning. Build random expressions both ways and compare values."""
import random

from unflash import expr as X

L = [X.raw("res", w, ("v", i)) for i, w in enumerate((1, 1, 2, 2, 4))]


class Ref:
    """Unsimplified twin of an expression: a function of the leaf values."""

    def __init__(self, e, f, w):
        self.e, self.f, self.w = e, f, w


def gen(r, d):
    m = X.mask
    if d == 0 or r.random() < .15:
        if r.random() < .35:
            w = r.choice((1, 1, 2, 4))
            v = r.choice((0, 1, 255, 0x80, 0xF0, 0x0F, 7, 0xFFFF, 0x100, r.getrandbits(32))) & m(w)
            return Ref(X.const(v, w), lambda env, v=v: v, w)
        l = r.choice(L)
        return Ref(l, lambda env: env[l], l.w)
    k = r.choice("byte cat cat zext sext un bin bin bin shift cmp".split())
    a = gen(r, d - 1)
    if k == "byte":
        i = r.randrange(a.w)
        return Ref(X.mk("byte", 1, a.e, i), lambda env: a.f(env) >> 8 * i & 255, 1)
    if k == "cat":
        n = r.choice((2, 4))
        if r.random() < .6:   # bytes of one value, often with a mask
            ps = []
            for i in range(n):
                b = Ref(X.mk("byte", 1, a.e, min(i, a.w - 1)), lambda env, i=min(i, a.w - 1): a.f(env) >> 8 * i & 255, 1)
                if r.random() < .3:
                    o, c = r.choice(("and", "or", "xor")), r.getrandbits(8)
                    b = Ref(X.mk(o, 1, b.e, X.const(c, 1)), lambda env, b=b, o=o, c=c: X._fold(o, 1, b.f(env), c), 1)
                elif r.random() < .2:
                    b = Ref(X.const(0, 1), lambda env: 0, 1)
                ps.append(b)
        else:
            ps = []
            for i in range(n):
                q = gen(r, d - 1)
                ps.append(Ref(X.mk("byte", 1, q.e, 0), lambda env, q=q: q.f(env) & 255, 1))
        return Ref(X.mk("cat", n, *[p.e for p in ps]), lambda env: sum(p.f(env) << 8 * i for i, p in enumerate(ps)), n)
    if k in ("zext", "sext"):
        w = r.choice([x for x in (1, 2, 4) if x >= a.w])
        s = lambda v: v | (m(w) ^ m(a.w)) if v >> (8 * a.w - 1) else v
        return Ref(X.mk(k, w, a.e), (lambda env: s(a.f(env))) if k == "sext" else a.f, w)
    if k == "un":
        o = r.choice(("neg", "com"))
        return Ref(X.mk(o, a.w, a.e), lambda env: (-a.f(env) if o == "neg" else ~a.f(env)) & m(a.w), a.w)
    if k == "shift":
        o, n = r.choice(("shl", "shr", "sar")), r.randrange(0, 8 * a.w)
        return Ref(X.mk(o, a.w, a.e, X.const(n, 1)), lambda env: X.evaluate(X.raw(o, a.w, X.const(a.f(env), a.w), X.const(n, a.w)), {}), a.w)
    b = gen(r, d - 1)
    if b.w != a.w:
        w = min(a.w, b.w)
        a, b = [Ref(X.lo(q.e, w), lambda env, q=q: q.f(env) & m(w), w) for q in (a, b)]
    if k == "cmp":
        o = r.choice(("eq", "ne", "ult", "uge", "slt", "sge"))
        e = X.mk("b2i", 1, X.cmp(o, a.e, b.e))
        return Ref(e, lambda env: X.evaluate(X.raw(o, 0, X.raw("const", a.w, a.f(env)), X.raw("const", a.w, b.f(env))), {}), 1)
    o = r.choice(("add", "sub", "and", "or", "xor", "mul"))
    return Ref(X.mk(o, a.w, a.e, b.e), lambda env: X._fold(o, a.w, a.f(env), b.f(env)), a.w)


def test_random_expressions():
    r = random.Random(1)
    for n in range(30000):
        t = gen(r, r.randint(1, 5))
        for _ in range(3):
            env = {l: r.choice((0, 1, X.mask(l.w), 1 << 8 * l.w - 1, r.getrandbits(8 * l.w))) for l in L}
            assert X.evaluate(t.e, env) == t.f(env), (n, t.e, env)


def test_mul16():
    a, b = L[2], L[3]
    p = lambda i, j: X.mk("mul", 2, X.zext(X.byte(a, i), 2), X.zext(X.byte(b, j), 2))
    hi = X.mk("add", 1, X.mk("add", 1, X.byte(p(0, 0), 1), X.byte(p(0, 1), 0)), X.byte(p(1, 0), 0))
    assert X.cat([X.byte(p(0, 0), 0), hi]) is X.mk("mul", 2, a, b)
