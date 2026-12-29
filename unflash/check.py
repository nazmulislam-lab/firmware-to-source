"""Run two firmwares on a simulated Uno with the same inputs and compare everything they do."""
import hashlib
import os
import pickle
import random
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

RUNNER = Path(os.environ.get("UNFLASH_RUNNER", Path(os.environ.get("UNFLASH_HOME", Path.home() / ".cache/unflash")) / "runner"))
SRC = Path(__file__).parent.parent / "sim" / "runner.c"


class NoSimulator(Exception):
    pass


def runner():
    if not RUNNER.exists() or RUNNER.stat().st_mtime < SRC.stat().st_mtime:
        RUNNER.parent.mkdir(parents=True, exist_ok=True)
        tmp = RUNNER.with_suffix(".%d" % os.getpid())
        try:
            subprocess.run(["gcc", "-O2", "-w", "-o", tmp, SRC, "-I/usr/include/simavr", "-I/usr/include/simavr/avr", "-lsimavr", "-lelf"], check=True, capture_output=True)
        except (OSError, subprocess.CalledProcessError):
            raise NoSimulator("the simulator is not installed (on Debian or Ubuntu: sudo apt install gcc libsimavr-dev libelf-dev)")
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


def run(hexfile, scen, us, keep=False):
    """Everything a firmware does with the given inputs: {channel: [(time, value)]}, and under "code" which words ran."""
    c = None
    if keep:
        key = hashlib.sha1(Path(hexfile).read_bytes() + Path(scen).read_bytes() + str(us).encode() + SRC.read_bytes() + b"2").hexdigest()
        c = Path(tempfile.gettempdir()) / "unflash-traces" / key
        if c.exists():
            return pickle.loads(c.read_bytes())
    with tempfile.TemporaryDirectory() as d:
        out = subprocess.run([str(runner()), str(hexfile), str(scen), str(us), d + "/cov"], capture_output=True, text=True, timeout=300).stdout
        ran = Path(d, "cov").read_bytes()
    tr = {}
    for l in out.splitlines():
        t, k, *v = l.split()
        ch = k + v[0] if k == "R" else k
        tr.setdefault(ch, []).append((int(t), int(v[-1])))
    tr["code"] = ran
    if c:
        c.parent.mkdir(exist_ok=True)
        tmp = c.with_suffix(".%d" % os.getpid())
        tmp.write_bytes(pickle.dumps(tr))
        tmp.rename(c)
    return tr


NAMES = {"U": "serial output", "I": "SPI", "W": "I2C", "X": "a crash", 0x24: "direction of pins 8-13", 0x25: "pins 8-13", 0x27: "direction of pins A0-A5", 0x28: "pins A0-A5",
         0x2A: "direction of pins 0-7", 0x2B: "pins 0-7", 0x44: "timer 0", 0x47: "PWM on pin 6", 0x48: "PWM on pin 5", 0x80: "timer 1", 0x88: "PWM on pin 9", 0x89: "PWM on pin 9",
         0x8A: "PWM on pin 10", 0x8B: "PWM on pin 10", 0xB0: "timer 2", 0xB3: "PWM on pin 11 or tone", 0xB4: "PWM on pin 3"}


def name(ch):
    k, _, bit = ch.partition(".")
    return NAMES.get(int(k[1:]) if k[0] == "R" else k, k) + (f", number {bit}" if bit else "")


PORTS = {0x24, 0x25, 0x27, 0x28, 0x2A, 0x2B}


def by_pin(tr):
    """The same trace with every pin on a line of its own."""
    out = {}
    for ch, ev in tr.items():
        if ch[0] != "R" or int(ch[1:]) not in PORTS:
            out[ch] = ev
            continue
        last = 0
        for t, v in ev:
            for k in range(8):
                if (v ^ last) >> k & 1:
                    out.setdefault(f"{ch}.{k}", []).append((t, v >> k & 1))
            last = v
    return out


def compare(a, b, us, slack=3000, drift=0.01):
    """None when the two traces agree, else a short description of the first difference.

    Values and their order must be identical on every channel. Times may differ by a little, because rebuilt code is
    never cycle-for-cycle the same."""
    tol = lambda t: slack + drift * t
    for ch in sorted(set(a) | set(b)):
        x, y = a.get(ch, []), b.get(ch, [])
        if ch == "code":
            continue
        if ch == "E":
            if x[-1][1] != y[-1][1]:
                return "EEPROM contents differ"
            continue
        for i, (p, q) in enumerate(zip(x, y)):
            if p[1] != q[1]:
                return f"{name(ch)}: event {i} is {q[1]} at {q[0]} us, expected {p[1]} at {p[0]} us"
            if abs(p[0] - q[0]) > tol(p[0]):
                return f"{name(ch)}: event {i} happens at {q[0]} us, expected {p[0]} us"
        n = min(len(x), len(y))
        for z, who in ((x[n:], "missing"), (y[n:], "extra")):
            if z and z[0][0] < us - tol(us):
                return f"{name(ch)}: {who} event {z[0][1]} at {z[0][0]} us"
    return None


PIN_ORDER = "every pin does the same, but pins that change within microseconds of each other swap order"


def check(orig, new, us=4_000_000, kinds=(0, 1, 2, 3), text=b"", cov=None):
    """Compare two firmwares under several sets of inputs: [(which inputs, first difference or None, number of events)].
    cov, a list, receives which program words of the original ran."""
    runner()
    with tempfile.TemporaryDirectory() as d:
        def one(k):
            s = Path(d) / f"s{k}"
            s.write_text(scenario(k, us, text))
            x, y = run(orig, s, us, True), run(new, s, us, True)
            diff = compare(x, y, us)
            if diff and not compare(by_pin(x), by_pin(y), us):
                diff = PIN_ORDER
            return k, diff, sum(len(v) for c, v in x.items() if c != "code"), x["code"]
        with ThreadPoolExecutor(int(os.environ.get("UNFLASH_JOBS", 4))) as ex:
            res = list(ex.map(one, kinds))
    if cov is not None:
        cov.extend(r[3] for r in res)
    return [r[:3] for r in res]
