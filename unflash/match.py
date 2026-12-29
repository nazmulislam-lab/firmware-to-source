"""Recognise library functions by comparing them with the learned signatures (sigs.json)."""
import json
import re
from pathlib import Path

from .api import CALLABLE
from .avr import BRANCHES

_DB = None


def db():
    global _DB
    if _DB is None:
        _DB = {}
        for s in json.loads(Path(__file__).with_name("sigs.json").read_text()):
            _DB.setdefault(s["toks"][0][0], []).append(s)
    return _DB


# r = result registers; each argument is a register list. Results that are truth values or have two parts are special.
W4A, W4B, W2A, W2B = (22, 23, 24, 25), (18, 19, 20, 21), (24, 25), (22, 23)
X, R18 = (26, 27), (18, 19)
HELPERS = {
    "__mulsi3": ((W4A, W4B), {W4A: "mul"}), "__mulhi3": ((W2A, W2B), {W2A: "mul"}),
    "__umulhisi3": ((X, R18), {W4A: "mul_uu"}), "__mulhisi3": ((X, R18), {W4A: "mul_ss"}),
    "__usmulhisi3": ((X, R18), {W4A: "mul_su"}), "__muluhisi3": ((X, W4B), {W4A: "mul_u4"}),
    "__mulshisi3": ((X, W4B), {W4A: "mul_s4"}), "__mulohisi3": ((X, W4B), {W4A: "mul_o4"}),
    "__mulhi_const_10": ((W2A,), {W2A: "mul10"}), "__mulsi_const_10": ((W4A,), {W4A: "mul10"}),
    "__udivmodhi4": ((W2A, W2B), {W2B: "udiv", W2A: "umod"}), "__divmodhi4": ((W2A, W2B), {W2B: "sdiv", W2A: "smod"}),
    "__udivmodsi4": ((W4A, W4B), {W4B: "udiv", W4A: "umod"}), "__divmodsi4": ((W4A, W4B), {W4B: "sdiv", W4A: "smod"}),
    "__udivmodqi4": (((24,), (22,)), {(24,): "udiv", (25,): "umod"}), "__divmodqi4": (((24,), (22,)), {(24,): "sdiv", (25,): "smod"}),
    "__negsi2": ((W4A,), {W4A: "neg"}),
    "__addsf3": ((W4A, W4B), {W4A: "fadd"}), "__subsf3": ((W4A, W4B), {W4A: "fsub"}), "__mulsf3": ((W4A, W4B), {W4A: "fmul"}),
    "__divsf3": ((W4A, W4B), {W4A: "fdiv"}), "__floatsisf": ((W4A,), {W4A: "i2f"}), "__floatunsisf": ((W4A,), {W4A: "u2f"}),
    "__fixsfsi": ((W4A,), {W4A: "f2i"}), "__fixunssfsi": ((W4A,), {W4A: "f2u"}),
    "__cmpsf2": ((W4A, W4B), {(24,): "fcmp"}), "__gesf2": ((W4A, W4B), {(24,): "fcmpg"}), "__unordsf2": ((W4A, W4B), {(24,): "funord"}),
}
ALIAS = {"_div": "__divmodhi4", "_ldiv": "__divmodsi4", "__eqsf2": "__cmpsf2", "__nesf2": "__cmpsf2", "__ltsf2": "__cmpsf2", "__lesf2": "__cmpsf2", "__gtsf2": "__gesf2",
         "__addsf3x": None, "__divsf3_pse": "__divsf3", "__mulsf3_pse": "__mulsf3"}


TONE = {"name": "_Z4tonehjm", "size": 0, "toks": [], "ret": ["void", 0], "params": [
    {"n": "_pin", "t": "unsigned char", "w": 1, "r": [24]}, {"n": "frequency", "t": "unsigned int", "w": 2, "r": [22, 23]},
    {"n": "duration", "t": "long unsigned int", "w": 4, "r": [18, 19, 20, 21]}]}
PORT = ("D", "Serial")
LOOSE = ("__fp_round", "__tablejump2__")
SHARED_OK = ("Serial", "timer0_", "vtable", "_ZTV", "__")      # data that the rebuilt sketch can reach by name


class Match:
    def __init__(self, sig, binds, shift=(), entry=0):
        self.sig, self.binds = sig, binds
        self.name = sig["name"]
        self.name = ALIAS.get(self.name, self.name) or self.name
        self.params = [{**p, "c": dict(shift)[p["n"]]} if p["n"] in dict(shift) else p for p in sig.get("params", [])]
        self.params = [{**p, "s": [f"{p['s'][0]}@{entry:x}", p["s"][1]]} if p.get("s") and ("D", f"{p['s'][0]}@{entry:x}") in binds else p for p in self.params]
        self.ret = sig.get("ret") or ["void", 0]
        self.helper = HELPERS.get(self.name)
        if self.name in ("_ZN6StringC2EPKc", "_ZN6StringC1EPKc") and len(sig["toks"]) < 25 and not any(t[0] == "std" for t in sig["toks"][:8]):
            self.name = "_ZN6StringaSEPKc"      # only the copying half: the same code serves  text = "..."


PIN_TABLES = {
    "digital_pin_to_port_PGM": bytes([4] * 8 + [2] * 6 + [3] * 6),
    "digital_pin_to_bit_mask_PGM": bytes([1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 1, 2, 4, 8, 16, 32]),
    "digital_pin_to_timer_PGM": bytes([0, 0, 0, 8, 0, 2, 1, 0, 0, 3, 4, 7, 0, 0, 0, 0, 0, 0, 0, 0]),
}
PORT_TABLES = {
    "port_to_mode_PGM": bytes([0, 0, 0, 0, 0x24, 0, 0x27, 0, 0x2A, 0]), "port_to_output_PGM": bytes([0, 0, 0, 0, 0x25, 0, 0x28, 0, 0x2B, 0]),
    "port_to_input_PGM": bytes([0, 0, 0, 0, 0x23, 0, 0x26, 0, 0x29, 0]),
}


def _try(prog, entry, sig, syms):
    a, bind, half = entry, {}, {}
    pins = {(o["n"], o["c"]) for o in sig.get("params") or () if o.get("c") is not None and o["n"].lstrip("_").lower().endswith("pin")}
    shift = {}

    def put(k, v):
        if k[1] in PIN_TABLES:
            # a function specialised for one pin reads the pin tables at a fixed place: work out which pin
            want = syms.get(k)
            if want is None:
                return False
            if v != want:
                if len(pins) != 1:
                    return False
                d = v - want
                n, c = next(iter(pins))
                if not 0 <= c + d < 20 or shift.setdefault(n, c + d) != c + d:
                    return False
            elif len(pins) == 1 and shift and k in syms:
                n, c = next(iter(pins))
                if shift.get(n, c) != c:
                    return False
            return True
        if bind.setdefault(k, v) != v or syms.get(k, v) != v:
            return False
        return True

    local = lambda k: (k[0], f"{k[1]}@{entry:x}") if k[0] == "D" and re.fullmatch(r"[a-z]\d|buf|next", k[1]) else k     # the training sketch's own variables
    put_ = put

    def put(k, v):
        return put_(local(k), v)

    for op, A, B in sig["toks"]:
        i = prog.insn(a)
        if i is None or i.op != op:
            return None
        if op in ("call", "jmp", "rcall", "rjmp") or op in BRANCHES:
            if isinstance(A, list):
                # a jump into the middle of a neighbour says what the linker put next door, not what this function is
                if A[1] != "?" and not (A[2] and not A[1].startswith(("__prologue", "__epilogue"))) and not put(("F", A[1]), i.a - A[2]):
                    return None
            elif i.a != entry + A:
                return None
            if op in BRANCHES or op in ("call", "jmp", "rcall", "rjmp"):
                a += i.size
                continue
        elif i.a != A:
            return None
        if isinstance(B, list) and B and B[0] in ("D", "F", "?"):
            if B[0] == "?":
                pass
            elif len(B) == 3:
                if not put((B[0], B[1]), i.b - B[2]):
                    return None
            else:
                k, s, off, part, neg, pm = B[0], B[1], B[2], B[3], B[4], B[5]
                half.setdefault((k, s, off, neg, pm), {}).setdefault(part, []).append(i.b)
        elif (tuple(B) if isinstance(B, list) else B) != i.b:
            return None
        a += i.size
    for (k, s, off, neg, pm), h in half.items():
        if len(h) < 2:
            continue
        if len(set(h["lo"])) > 1 or len(set(h["hi"])) > 1:
            continue
        v = h["lo"][0] | h["hi"][0] << 8
        if neg:
            v = -v & 0xFFFF
        if pm:
            v *= 2
        if not put((k, s), v - off & 0xFFFF):
            return None
    return bind, shift, entry


def other_print(m, to):
    """println(text in flash) and println(text in RAM) are the same code around a different print."""
    f, t = m.sig["name"], None
    if "PK19__FlashStringHelper" in f:
        t = {**m.sig, "name": f.replace("PK19__FlashStringHelper", "PKc"), "params": [{**p, "n": "c", "t": "const char*"} if p["n"] == "ifsh" else p for p in m.sig["params"]]}
    elif f == "_ZN5Print7printlnEPKc":
        t = {**m.sig, "name": "_ZN5Print7printlnEPK19__FlashStringHelper", "params": [{**p, "n": "ifsh", "t": "const __FlashStringHelper*"} if p["n"] == "c" else p for p in m.sig["params"]]}
    if not t or not any("PKc" in n if "PKc" in t["name"] else "Flash" in n for n in to):
        return None
    return Match(t, {k: v for k, v in m.binds.items() if "print" not in k[1] or "println" in k[1]})


def is_function(prog, entry, name):
    """Does the code at entry look like the library function `name`?"""
    first = prog.insn(entry)
    return first is not None and any(s["name"] == name and _try(prog, entry, s, {}) is not None for s in db().get(first.op, ()))


def match_all(prog):
    """Name every library function in the program. Returns {symbol: address} for the library data it found."""
    known = {}
    for n, t in {**PIN_TABLES, **PORT_TABLES}.items():
        a = prog.code.find(t)
        if a >= 0:
            known["F", n] = a
    syms = dict(known)
    res = {}
    base = db()
    order = sorted(prog.funcs)
    for e in order:
        first = prog.insn(e)
        for s in base.get(first.op, ()):
            if len(s["toks"]) < 3 and ALIAS.get(s["name"], s["name"]) not in HELPERS:
                continue
            b = _try(prog, e, s, known)
            if b is not None:
                res.setdefault(e, []).append(Match(s, *b))
    for _ in range(3):      # what a function calls must itself look like what the signature says it calls
        names = {e: {m.sig["name"] for m in ms} for e, ms in res.items()}
        for e, ms in res.items():
            keep = [m for m in ms if all(k[0] != "F" or v not in names or not names[v] or k[1] in names[v] for k, v in m.binds.items())]
            # "call the body, then round" fits multiplication and division alike: such a stub is only what its body says it is
            stub = [m for m in ms if all(t[0] in ("call", "jmp", "rcall", "rjmp") for t in m.sig["toks"])]
            if len({m.name for m in stub}) < 2:
                stub = []
            keep = [m for m in keep if m not in stub or all(k[0] != "F" or k[1] in names.get(v, ()) or k[1] in LOOSE for k, v in m.binds.items())]
            if not keep and stub:
                res[e] = [m for m in ms if m not in stub]
            elif keep:
                res[e] = keep
            else:
                res[e] = [x for x in (other_print(m, {n for k, v in m.binds.items() if k[0] == "F" for n in names.get(v, ())}) for m in ms) if x] or ms
    # long matches settle the symbols first; drop candidates that disagree with them
    done = {}
    while True:
        best = None
        for e, ms in res.items():
            if e in done:
                continue
            for m in ms:
                # Serial's own code says where Serial is; a print function may have been compiled for another object
                own = "HardwareSerial" in m.name or m.name.startswith("__vector_") or m.name == "_Z14serialEventRunv"
                if all(syms.get(k, v) == v or k == PORT and not own for k, v in m.binds.items()) and syms.get(("F", m.name), e) == e or m.helper:
                    if best is None or m.sig["size"] > best[1].sig["size"]:
                        best = (e, m)
        if best is None:
            break
        e, m = best
        done[e] = m
        own = "HardwareSerial" in m.name or m.name.startswith("__vector_") or m.name == "_Z14serialEventRunv"
        for k, v in m.binds.items():
            if k != PORT or own:
                syms.setdefault(k, v)
    for e, m in done.items():
        prog.funcs[e].name = m.name
        usable = m.helper or m.name in CALLABLE or m.name.startswith("__vector_") or m.name == "_Z14serialEventRunv"
        if m.ret[0] in ("String", "SPISettings") or any(p.get("t") == "SPISettings" for p in m.params):
            usable = False
        if any(p["n"] != "this" and "r" not in p and "c" not in p and "s" not in p for p in m.params):
            usable = False      # an argument was dropped in a way the debug information does not explain
        prog.funcs[e].lib = m if usable else None
    for _ in range(4):      # printing a number prints text, so both go to the same object
        for m in done.values():
            for k, v in list(m.binds.items()):
                if k[0] == "F" and v in done and PORT in done[v].binds:
                    m.binds.setdefault(PORT, done[v].binds[PORT])
    # a callee only seen through a caller's signature is known too
    for (k, n), v in syms.items():
        if k == "F" and v in prog.funcs and prog.funcs[v].name is None:
            prog.funcs[v].name = n
    prog.syms = syms
    # a function that keeps its notes in tone()'s own variables is tone(), however it was compiled
    count = syms.get(("D", "timer2_toggle_count"))
    for e, f in prog.funcs.items():
        if count and not f.lib and not f.isr and f.name in (None, "_Z4tonehjm"):
            st = {i.a for i in f.insns.values() if i.op == "sts"}
            if {count, count + 3, 0xB3, syms.get(("D", "_ZL9tone_pins"))} <= st and any(e in g.calls for g in prog.funcs.values()):
                f.maybe_tone = True
    return syms


def untangle(prog, user):
    """Library functions that share private variables with code we could not name have to be written out as well."""
    data = {v: k[1] for k, v in prog.syms.items() if k[0] == "D" and not k[1].startswith(SHARED_OK)}
    libs = [f for f in prog.funcs.values() if f.lib and not f.lib.helper]
    again = False
    while True:
        seen = {i.b if i.op == "lds" else i.a for e in user(prog) for i in prog.funcs[e].insns.values() if i.op in ("lds", "sts")}
        bad = {v for v in data if v in seen}
        hit = [f for f in libs if f.lib and any(k[0] == "D" and v in bad for k, v in f.lib.binds.items())]
        if not hit:
            return again
        for f in hit:
            f.lib = None
        again = True
