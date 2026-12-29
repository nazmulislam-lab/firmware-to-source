"""Build an Arduino sketch for the Uno with the flags the Arduino IDE uses.

usage: python3 tools/build.py SKETCH.ino OUTDIR   -> OUTDIR/fw.elf, OUTDIR/fw.hex
"""
import hashlib, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

CORE = Path(os.environ.get("ARDUINO_AVR", "") or next(iter(sorted(Path.home().glob("*/dl/core/Ard*"))), "/home/user/dl/core/ArduinoCore-avr-1.8.6"))
CACHE = Path(os.environ.get("UNFLASH_CACHE", "/tmp/unflash-core"))
DBG = os.environ.get("UNFLASH_DBG", "-g")
DEF = ["-mmcu=atmega328p", "-DF_CPU=16000000L", "-DARDUINO=10819", "-DARDUINO_AVR_UNO", "-DARDUINO_ARCH_AVR"]
CF = ["-c", DBG, "-Os", "-w", "-std=gnu11", "-ffunction-sections", "-fdata-sections", "-flto", "-fno-fat-lto-objects"]
CXXF = ["-c", DBG, "-Os", "-w", "-std=gnu++11", "-fpermissive", "-fno-exceptions", "-ffunction-sections",
        "-fdata-sections", "-fno-threadsafe-statics", "-Wno-error=narrowing", "-flto"]
SF = ["-c", DBG, "-x", "assembler-with-cpp", "-flto"]
LIBS = ["EEPROM", "SPI", "SoftwareSerial", "Wire"]


class BuildError(Exception):
    pass


def run(cmd):
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    if r.returncode:
        raise BuildError(r.stderr[-6000:])
    return r.stdout


def incs(libs=()):
    out = ["-I", CORE / "cores/arduino", "-I", CORE / "variants/standard"]
    for l in libs:
        out += ["-I", CORE / "libraries" / l / "src"]
        if (CORE / "libraries" / l / "src/utility").exists():
            out += ["-I", CORE / "libraries" / l / "src/utility"]
    return out


def compile_one(src, obj, libs=()):
    ext = Path(src).suffix
    cc, fl = {".c": ("avr-gcc", CF), ".cpp": ("avr-g++", CXXF), ".S": ("avr-gcc", SF)}[ext]
    run([cc, *fl, *DEF, *incs(libs), src, "-o", obj])
    return obj


def objs_for(name, root, libs=()):
    d = CACHE / name
    srcs = [p for p in sorted(root.rglob("*")) if p.suffix in (".c", ".cpp", ".S")]
    done = d / "done"
    if not done.exists():
        d.mkdir(parents=True, exist_ok=True)
        with ThreadPoolExecutor(4) as ex:
            list(ex.map(lambda s: compile_one(s, d / (s.name + ".o"), libs), srcs))
        done.write_text("")
    return [d / (s.name + ".o") for s in srcs]


def core_archive():
    a = CACHE / "core.a"
    if not a.exists():
        o = objs_for("core", CORE / "cores/arduino")
        tmp = a.with_suffix(".tmp%d" % os.getpid())
        run(["avr-gcc-ar", "rcs", tmp, *o])
        tmp.rename(a)
    return a


PROTO = re.compile(r"^[ \t]*((?:unsigned |signed |const |static |inline )*[A-Za-z_][\w:<>]*[\s*&]+)([A-Za-z_]\w*)\s*\(([^;{}()]*)\)\s*\{", re.M)


def preprocess(ino, text=None):
    """What the IDE does: include Arduino.h and add prototypes ahead of the first definition."""
    t = Path(ino).read_text(errors="replace") if text is None else text
    clean = re.sub(r"/\*.*?\*/", lambda m: re.sub(r"[^\n]", " ", m.group()), t, flags=re.S)
    clean = re.sub(r"//[^\n]*", lambda m: " " * len(m.group()), clean)
    ms = [m for m in PROTO.finditer(clean) if m.group(1).split()[0] not in ("else", "return", "struct", "class")]
    if not ms:
        return "#include <Arduino.h>\n" + t
    pos = ms[0].start()
    protos = "".join(f"{m.group(1).strip()} {m.group(2)}({m.group(3)});\n" for m in ms if "=" not in m.group(3))
    return '#include <Arduino.h>\n#line 1\n' + t[:pos] + "\n" + protos + t[pos:]


def build(ino, out, text=None, extra_ld=()):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    src = preprocess(ino, text)
    libs = [l for l in LIBS if re.search(rf"#include\s*[<\"]{l}\.h", src)]
    cpp = out / "sketch.cpp"
    cpp.write_text(src)
    objs = [compile_one(cpp, out / "sketch.o", libs)]
    for l in libs:
        objs += objs_for("lib_" + l, CORE / "libraries" / l / "src", libs)
    elf = out / "fw.elf"
    run(["avr-gcc", "-w", "-Os", DBG, "-flto", "-fuse-linker-plugin", "-Wl,--gc-sections", "-mmcu=atmega328p",
         *extra_ld, "-o", elf, *objs, core_archive(), "-lm"])
    run(["avr-objcopy", "-O", "ihex", "-R", ".eeprom", elf, out / "fw.hex"])
    return out / "fw.hex"


if __name__ == "__main__":
    print(build(sys.argv[1], sys.argv[2]))
