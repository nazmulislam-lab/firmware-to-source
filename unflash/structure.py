"""Turn a control-flow graph into nested if / while / switch statements. Whatever does not nest becomes a goto, which is
always correct. Input blocks are opaque; the result is a small tree:

  ("block", b)  ("if", cond, then, else)  ("loop", body)  ("goto", b)  ("label", b)  ("edge", p, s)
  ("switch", b, [(values, body)])  ("return", b)  ("break",) ("continue",)   and lists of these.
"""


class Graph:
    def __init__(self, entry, term, order, idom):
        self.entry, self.term, self.idom = entry, term, idom
        self.num = {b: i for i, b in enumerate(order)}
        self.order = order
        self.pred = {b: [] for b in order}
        for b in order:
            for s in dict.fromkeys(succs(term[b])):
                self.pred[s].append(b)
        self.kids = {b: [] for b in order}
        for b in order:
            if b != entry:
                self.kids[idom[b]].append(b)

    def dom(self, a, b):
        while self.num[b] > self.num[a]:
            b = self.idom[b]
        return a == b


def succs(t):
    if t[0] == "br":
        return [t[2], t[3]]
    if t[0] == "jmp":
        return [t[1]]
    if t[0] == "sw":
        return list(t[2])
    return []


def structure(g):
    heads = {}
    for b in g.order:
        for s in succs(g.term[b]):
            if g.num[s] <= g.num[b]:
                if not g.dom(s, b):
                    return flat(g)          # irreducible: fall back to labels and gotos
                heads.setdefault(s, set()).add(b)
    loops = {}
    for h, latches in heads.items():
        body, todo = {h}, list(latches)
        while todo:
            x = todo.pop()
            if x not in body:
                body.add(x)
                todo += g.pred[x]
        loops[h] = body

    fwd = {b: [p for p in g.pred[b] if g.num[p] < g.num[b]] for b in g.order}
    inside = {}

    def innermost(b):
        best = None
        for h, body in loops.items():
            if b in body and (best is None or len(body) < len(loops[best])):
                best = h
        return best
    placed = set()

    # each block is placed by one owner: its immediate dominator, or the outermost loop that it has left
    def owner(b):
        d = g.idom[b]
        o = d
        x = innermost(d)
        while x is not None:
            if b not in loops[x]:
                o = x
            outer = [h for h in loops if h != x and loops[x] < loops[h]]
            x = min(outer, key=lambda h: len(loops[h])) if outer else None
        return o
    after = {b: [] for b in g.order}
    into = {b: [] for b in g.order}
    for b in g.order:
        if b == g.entry:
            continue
        o = owner(b)
        if o in loops and b not in loops[o] and o != b:
            after[o].append(b)
        elif len(fwd[b]) > 1:
            into[o].append(b)
        # otherwise it is nested at its only incoming edge

    nested_ok = {b for b in g.order if b != g.entry and not any(b in after[x] or b in into[x] for x in g.order)}

    def edge(p, s):
        out = [("edge", p, s)]
        if s in nested_ok and g.num[s] > g.num[p]:
            return out + tree(s)
        return out + [("goto", s)]

    def tree(b):
        inner = [("block", b)]
        t = g.term[b]
        if t[0] == "jmp":
            inner += edge(b, t[1])
        elif t[0] == "br":
            inner.append(("if", ("cond", b, True), edge(b, t[2]), edge(b, t[3])))
        elif t[0] == "sw":
            cases = {}
            for k, s in enumerate(t[2]):
                cases.setdefault(s, []).append(k)
            inner.append(("switch", b, [(v, edge(b, s)) for s, v in cases.items()]))
        else:
            inner.append(("return", b))
        for m in into[b]:
            t_ = tree(m)
            inner += t_ if t_[0] == ("label", m) else [("label", m)] + t_
        if b in loops:
            out = [("label", b), ("loop", inner, b)]
        else:
            out = inner
        for m in after[b]:
            t_ = tree(m)
            out += t_ if t_[0] == ("label", m) else [("label", m)] + t_
        return out

    return tidy(tree(g.entry))


def flat(g):
    out = []
    for i, b in enumerate(g.order):
        out += [("label", b), ("block", b)]
        t = g.term[b]
        if t[0] == "jmp":
            out += [("edge", b, t[1]), ("goto", t[1])]
        elif t[0] == "br":
            out.append(("if", ("cond", b, True), [("edge", b, t[2]), ("goto", t[2])], [("edge", b, t[3]), ("goto", t[3])]))
        elif t[0] == "sw":
            out.append(("switch", b, [([k], [("edge", b, s), ("goto", s)]) for k, s in enumerate(t[2])]))
        else:
            out.append(("return", b))
    return tidy(out)


def ends(seq):
    """Does control never run off the end of this sequence?"""
    if not seq:
        return False
    x = seq[-1]
    if x[0] in ("goto", "return", "break", "continue"):
        return True
    if x[0] == "if":
        return ends(x[2]) and ends(x[3])
    if x[0] == "loop":
        return not has_break(x[1])
    return False


def has_break(seq):
    for x in seq:
        if x[0] == "break":
            return True
        if x[0] == "if" and (has_break(x[2]) or has_break(x[3])):
            return True
    return False


def targets(seq, acc=None):
    acc = set() if acc is None else acc
    for x in seq:
        if x[0] == "goto":
            acc.add(x[1])
        elif x[0] == "if":
            targets(x[2], acc)
            targets(x[3], acc)
        elif x[0] == "loop":
            targets(x[1], acc)
        elif x[0] == "switch":
            for _, b in x[2]:
                targets(b, acc)
    return acc


def tidy(tree):
    """Drop gotos that go where control goes anyway, and turn loop exits into break and continue."""
    def walk(seq, nxt, brk, cont, sw):
        # nxt: labels that directly follow this sequence; brk/cont: labels reached by break/continue
        out = []
        for i, x in enumerate(seq):
            follow = set()
            j = i + 1
            while j < len(seq) and seq[j][0] == "label":
                follow.add(seq[j][1])
                j += 1
            if j >= len(seq):
                follow |= nxt
            if x[0] == "goto":
                if x[1] in follow:
                    continue
                if x[1] in brk:
                    out.append(("break",))
                elif x[1] in cont:
                    out.append(("continue",))
                else:
                    out.append(x)
            elif x[0] == "if":
                a, b = walk(x[2], follow, brk, cont, sw), walk(x[3], follow, brk, cont, sw)
                out.append(("if", x[1], a, b))
            elif x[0] == "loop":
                out.append(("loop", walk(x[1], {x[2]}, follow, {x[2]}, False), x[2]))
            elif x[0] == "switch":
                # inside a switch, break leaves the switch, so loop exits need goto; continue still works
                out.append(("switch", x[1], [(v, walk(b, set(), follow, cont, True)) for v, b in x[2]]))
            else:
                out.append(x)
            if ends(out) and not any(y[0] == "label" for y in seq[i + 1:i + 2]):
                rest = seq[i + 1:]
                k = next((k for k, y in enumerate(rest) if y[0] == "label"), None)
                if k is None:
                    break
        return out
    t = walk(tree, set(), set(), set(), False)
    for _ in range(3):
        used = targets(t)
        t = strip(t, used)
    return t


def strip(seq, used):
    out = []
    for x in seq:
        if x[0] == "label" and x[1] not in used:
            continue
        if x[0] == "if":
            a, b = strip(x[2], used), strip(x[3], used)
            x = ("if", x[1], a, b)
        elif x[0] == "loop":
            x = ("loop", strip(x[1], used), x[2])
        elif x[0] == "switch":
            x = ("switch", x[1], [(v, strip(b, used)) for v, b in x[2]])
        out.append(x)
    return out
