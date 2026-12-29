"""Run two firmwares on a simulated Uno with the same inputs and compare everything they do."""
import hashlib
import os
import pickle
import random
import subprocess
import tempfile
from pathlib import Path

RUNNER = Path(os.environ.get("UNFLASH_RUNNER", "/tmp/unflash-runner"))
SRC = Path(__file__).parent.parent / "sim" / "runner.c"


def runner():
    if not RUNNER.exists() or RUNNER.stat().st_mtime < SRC.stat().st_mtime:
        tmp = RUNNER.with_suffix(".%d" % os.getpid())
        subprocess.run(["gcc", "-O2", "-w", "-o", tmp, SRC, "-I/usr/include/simavr", "-I/usr/include/simavr/avr", "-lsimavr", "-lelf"], check=True)
        tmp.rename(RUNNER)
    return RUNNER


def scenario(kind, us, text=b""):
    """Inputs over time. kind 0: everything low. 1: everything high. 2+: buttons, dials and typed text at random."""
    ev = []
    r = random.Random(kind)
    if kind < 2:
        ev += [(0, "P", p, kind) for p in range(20)] + [(0, "A", c, (30, 4900)[kind]) for c in range(6)]
        if kind and text:
            ev += [(200000 + 30000 * i, "S", c, 0) for i, c in enumerate(text)]
    else:
        lv = [r.randint(0, 1) for _ in range(20)]
        ev += [(0, "P", p, lv[p]) for p in range(20)] + [(0, "A", c, r.randint(0, 5000)) for c in range(6)]
        for p in range(20):
            t = 0
            while True:
                t += int(r.choice((8e3, 9e4, 2.5e5, 7e5)) * r.uniform(.5, 1.5))
                if t >= us:
                    break
                lv[p] ^= 1
                ev.append((t, "P", p, lv[p]))
        for c in range(6):
            t = 0
            while True:
                t += int(r.uniform(1.5e5, 6e5))
                if t >= us:
                    break
                ev.append((t, "A", c, r.randint(0, 5000)))
        pool = (text or b"") + bytes(range(48, 58)) + b"HLabcdeRGB ,.\n\r"
        t = 100000
        while t < us:
            for _ in range(r.randint(1, 12)):
                ev.append((t, "S", r.choice(pool), 0))
                t += 1200
            if r.random() < .5:
                ev.append((t, "S", 10, 0))
            t += int(r.uniform(5e4, 6e5))
    ev.sort(key=lambda e: e[0])
    return "".join(f"{t} {k} {a} {b}\n" for t, k, a, b in ev)


def run(hexfile, scen, us, cov=None, keep=False):
    if keep:
        key = hashlib.sha1(Path(hexfile).read_bytes() + Path(scen).read_bytes() + str(us).encode() + SRC.read_bytes()).hexdigest()
        c = Path(tempfile.gettempdir()) / "unflash-traces" / key
        if c.exists():
            return pickle.loads(c.read_bytes())
        t = run(hexfile, scen, us)
        c.parent.mkdir(exist_ok=True)
        c.write_bytes(pickle.dumps(t))
        return t
    cmd = [str(runner()), str(hexfile), str(scen), str(us)] + ([str(cov)] if cov else [])
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=300).stdout
    tr = {}
    for l in out.splitlines():
        t, k, *v = l.split()
        ch = k + v[0] if k == "R" else k
        tr.setdefault(ch, []).append((int(t), int(v[-1])))
    return tr


def compare(a, b, us, slack=3000, drift=0.01):
    """None when the two traces agree, else a short description of the first difference.

    Values and their order must be identical on every channel. Times may differ by a little, because rebuilt code is
    never cycle-for-cycle the same."""
    tol = lambda t: slack + drift * t
    for ch in sorted(set(a) | set(b)):
        x, y = a.get(ch, []), b.get(ch, [])
        if ch == "E":
            if x[-1][1] != y[-1][1]:
                return "EEPROM contents differ"
            continue
        for i, (p, q) in enumerate(zip(x, y)):
            if p[1] != q[1]:
                return f"{ch}: event {i} is {q[1]} at {q[0]} us, expected {p[1]} at {p[0]} us"
            if abs(p[0] - q[0]) > tol(p[0]):
                return f"{ch}: event {i} happens at {q[0]} us, expected {p[0]} us"
        n = min(len(x), len(y))
        for z, who in ((x[n:], "missing"), (y[n:], "extra")):
            if z and z[0][0] < us - tol(us):
                return f"{ch}: {who} event {z[0][1]} at {z[0][0]} us"
    return None


def check(orig, new, us=4_000_000, kinds=(0, 1, 2, 3), text=b"", cov=None):
    res = []
    with tempfile.TemporaryDirectory() as d:
        for k in kinds:
            s = Path(d) / f"s{k}"
            s.write_text(scenario(k, us, text))
            c = Path(d) / f"c{k}" if cov is not None else None
            x, y = run(orig, s, us, c, keep=cov is None), run(new, s, us, keep=True)
            if cov is not None:
                cov.append(c.read_bytes())
            res.append((k, compare(x, y, us), sum(len(v) for v in x.values())))
    return res
