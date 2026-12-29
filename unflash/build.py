"""Build an Arduino sketch for the Uno with the flags the Arduino IDE uses.

usage: python3 -m unflash.build SKETCH.ino OUTDIR   -> OUTDIR/fw.elf, OUTDIR/fw.hex
"""
import io, os, re, shutil, subprocess, sys, tarfile, urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HOME = Path(os.environ.get("UNFLASH_HOME", Path.home() / ".cache/unflash"))
CORE_URL = "https://codeload.github.com/arduino/ArduinoCore-avr/tar.gz/refs/tags/1.8.6"


IDE = [Path.home() / ".arduino15", Path.home() / "Library/Arduino15", Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData/Local")) / "Arduino15"]      # Linux, Mac, Windows


def find_compiler():
    """Use the avr-gcc that came with the Arduino IDE when there is none on the PATH."""
    if not shutil.which("avr-gcc"):
        for d in (d for i in IDE for d in sorted(i.glob("packages/arduino/tools/avr-gcc/*/bin"), reverse=True)):
            os.environ["PATH"] += os.pathsep + str(d)


def find_core():
    """The Arduino core: $ARDUINO_AVR, our own copy, the Arduino IDE's or the distribution's."""
    places = [HOME / "ArduinoCore-avr-1.8.6", *(p for i in IDE for p in sorted(i.glob("packages/arduino/hardware/avr/*"), reverse=True)),
              Path("/usr/share/arduino/hardware/arduino/avr")]
    if os.environ.get("ARDUINO_AVR"):
        places = [Path(os.environ["ARDUINO_AVR"])]
    return next((p for p in places if (p / "cores/arduino/Arduino.h").exists()), places[0])


find_compiler()
CORE = find_core()
CACHE = Path(os.environ.get("UNFLASH_CACHE", HOME / "objects"))
DBG = os.environ.get("UNFLASH_DBG", "-g")
DEF = ["-mmcu=atmega328p", "-DF_CPU=16000000L", "-DARDUINO=10819", "-DARDUINO_AVR_UNO", "-DARDUINO_ARCH_AVR"]
CF = ["-c", DBG, "-Os", "-w", "-std=gnu11", "-ffunction-sections", "-fdata-sections", "-flto", "-fno-fat-lto-objects"]
CXXF = ["-c", DBG, "-Os", "-w", "-std=gnu++11", "-fpermissive", "-fno-exceptions", "-ffunction-sections",
        "-fdata-sections", "-fno-threadsafe-statics", "-Wno-error=narrowing", "-flto"]
SF = ["-c", DBG, "-x", "assembler-with-cpp", "-flto"]
LIBS = ["EEPROM", "SPI", "SoftwareSerial", "Wire"]
EXTRA = Path(os.environ.get("ARDUINO_LIBS", Path.home() / "Arduino/libraries"))       # Servo, LiquidCrystal and friends, if you have them


def lib_dirs(l):
    """Where a library's headers and AVR sources are."""
    for r in (CORE / "libraries" / l, EXTRA / l, EXTRA / f"{l}-master"):
        if (r / "src").exists():
            return r / "src", [d for d in (r / "src", r / "src/utility", r / "src/avr") if d.exists()]
    return None, []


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
        for d in lib_dirs(l)[1]:
            out += ["-I", d]
    return out


def compile_one(src, obj, libs=()):
    ext = Path(src).suffix
    cc, fl = {".c": ("avr-gcc", CF), ".cpp": ("avr-g++", CXXF), ".S": ("avr-gcc", SF)}[ext]
    run([cc, *fl, *DEF, *incs(libs), src, "-o", obj])
    return obj


def objs_for(name, root, libs=()):
    d = CACHE / name
    srcs = [p for p in sorted(root.rglob("*")) if p.suffix in (".c", ".cpp", ".S") and p.parent.name in (root.name, "utility", "avr")]
    done = d / "done"
    if not done.exists():
        d.mkdir(parents=True, exist_ok=True)
        with ThreadPoolExecutor(4) as ex:
            list(ex.map(lambda s: compile_one(s, d / (s.name + ".o"), libs), srcs))
        done.write_text("")
    return [d / (s.name + ".o") for s in srcs]


def setup():
    """Fetch the Arduino core (LGPL) if this computer has none. Returns what is still missing."""
    global CORE
    need = [t for t in ("avr-gcc", "avr-g++", "avr-objcopy", "avr-gcc-ar") if not shutil.which(t)]
    if not (CORE / "cores/arduino/Arduino.h").exists():
        HOME.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(CORE_URL) as r:
            tarfile.open(fileobj=io.BytesIO(r.read())).extractall(HOME, filter="data")
        CORE = find_core()
    return need


def core_archive():
    a = CACHE / "core.a"
    if not a.exists():
        o = objs_for("core", CORE / "cores/arduino")
        tmp = a.with_suffix(".tmp%d" % os.getpid())
        run(["avr-gcc-ar", "rcs", tmp, *o])
        tmp.rename(a)
    return a


PROTO = re.compile(r"^((?:unsigned |signed |const |static |inline )*[A-Za-z_][\w:<>]*[\s*&]+)([A-Za-z_]\w*)\s*\(([^;{}()]*)\)\s*\{", re.M)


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
    libs = [l for l in dict.fromkeys(LIBS + re.findall(r"#include\s*[<\"](\w+)\.h", src)) if re.search(rf"#include\s*[<\"]{l}\.h", src) and lib_dirs(l)[0]]
    cpp = out / "sketch.cpp"
    cpp.write_text(src)
    objs = [compile_one(cpp, out / "sketch.o", libs)]
    for l in libs:
        objs += objs_for("lib_" + l, lib_dirs(l)[0], libs)
    elf = out / "fw.elf"
    run(["avr-gcc", "-w", "-Os", DBG, "-flto", "-fuse-linker-plugin", "-Wl,--gc-sections", "-mmcu=atmega328p",
         *extra_ld, "-o", elf, *objs, core_archive(), "-lm"])
    run(["avr-objcopy", "-O", "ihex", "-R", ".eeprom", elf, out / "fw.hex"])
    return out / "fw.hex"


if __name__ == "__main__":
    print(build(sys.argv[1], sys.argv[2]))
