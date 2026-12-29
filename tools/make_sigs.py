"""Learn what the Arduino core, avr-libc and libgcc look like once compiled.

Builds many small random sketches that call the library in different ways, then records each library function's
instructions with every address replaced by the symbol it points at, plus where its arguments arrive (from the
debug information). None of the sketches used to test the decompiler are read here.

usage: python3 tools/make_sigs.py COUNT WORKDIR   -> unflash/sigs.json
"""
import json, os, random, re, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ["UNFLASH_DBG"] = "-gdwarf-4"
os.environ["UNFLASH_CACHE"] = "/tmp/unflash-core-dwarf"
sys.path.insert(0, str(Path(__file__).parent.parent))
from unflash import build
from unflash.avr import BRANCHES, decode

INT = ["a", "b", "g1", "g2", "arr[a & 3]", "3", "7", "13", "9", "A0", "2", "100", "1000", "a + b", "analogRead(A1)"]
PIN = ["a", "b", "3", "5", "6", "7", "9", "10", "11", "13", "2", "A0", "pins[a & 3]", "g1"]
VAL = ["HIGH", "LOW", "a", "!digitalRead(4)", "b & 1"]
FLT = ["f1", "f2", "f1 * 1.5", "f1 / f2", "a * 0.5", "sqrt(f1)", "f1 + f2", "f1 - 2.0", "(float)l1"]
LNG = ["l1", "u1", "millis()", "l1 * 3", "l1 / 7", "u1 % 60", "micros()", "l1 + a", "u1 / 1000"]
STR = ['"hello"', '"x"', '"value = "', '"\\t"']
S = {
    "digital": ["pinMode({P}, OUTPUT);", "pinMode({P}, INPUT);", "pinMode({P}, INPUT_PULLUP);", "pinMode({P}, {I});",
                "digitalWrite({P}, {V});", "digitalWrite({P}, {V});", "g1 = digitalRead({P});", "if (digitalRead({P}) == HIGH) g2++;",
                "for (int i = 2; i < 8; i++) pinMode(i, OUTPUT);", "for (int i = 2; i < 8; i++) digitalWrite(i, LOW);"],
    "time": ["delay({I});", "delay(1000);", "delay({L});", "delayMicroseconds({I});", "u1 = millis();", "u1 = micros();",
             "if (millis() - u1 > 500) {{ u1 = millis(); g1 = !g1; }}"],
    "analog": ["g1 = analogRead({P});", "g2 = analogRead(A0);", "analogWrite({P}, {I});", "analogWrite(9, g1 / 4);",
               "g1 = map(g2, 0, 1023, 0, 255);", "g1 = map({I}, g1, g2, {I}, 50);", "analogReference(INTERNAL);",
               "g1 = constrain(g1, 0, 255);"],
    "adv": ["tone({P}, {I}, {L});", "tone({P}, {I});", "noTone({P});", "u1 = pulseIn({P}, HIGH);", "u1 = pulseIn({P}, {V}, 20000);",
            "shiftOut({P}, {P}, MSBFIRST, {I});", "shiftOut(4, 5, LSBFIRST, {I});", "g1 = shiftIn({P}, {P}, MSBFIRST);",
            "attachInterrupt(digitalPinToInterrupt(2), u_isr, RISING);", "attachInterrupt(1, u_isr, CHANGE);", "detachInterrupt(0);",
            "g1 = random({I});", "g1 = random(10, {I});", "randomSeed(analogRead(0));", "l1 = random(300);", "u1 = pulseInLong({P}, LOW);"],
    "print": ["Serial.print({I});", "Serial.println({I});", "Serial.print({S});", "Serial.println({S});", "Serial.println();",
              "Serial.print({L});", "Serial.println({L});", "Serial.print({F});", "Serial.println({F});", "Serial.print({F}, 3);",
              "Serial.print({I}, HEX);", "Serial.print({I}, BIN);", "Serial.println({I}, OCT);", "Serial.println({I}, DEC);", "Serial.write({I});",
              "Serial.print((char)g1);", "Serial.println((char)a);", "Serial.write(arr2, 4);", "Serial.write({S});", "Serial.print('c');",
              "Serial.print(F(\"flash text\"));", "Serial.println(F(\"flash line\"));", "Serial.print((byte)g1);", "Serial.print((unsigned int)g1);",
              "Serial.print(ch);", "Serial.println(buf);", "Serial.flush();"],
    "read": ["g1 = Serial.read();", "if (Serial.available() > 0) g1 = Serial.read();", "while (Serial.available() == 0) ;",
             "g1 = Serial.parseInt();", "f1 = Serial.parseFloat();", "g1 = Serial.peek();", "Serial.setTimeout({I});",
             "g1 = Serial.readBytes(buf, 8);", "g1 = Serial.readBytesUntil('\\n', buf, 8);", "g1 = Serial.available();", "if (Serial.find(\"ab\")) g2++;",
             "g1 = Serial.availableForWrite();", "while (!Serial) ;"],
    "string": ["s1 += (char)g1;", "s1 += \"abc\";", "s1 = \"new\";", "s1 = \"\";", "s2 = s1 + g1;", "s2 = s1 + \"x\" + g2;", "Serial.println(s1);",
               "g1 = s1.length();", "g1 = s1.toInt();", "g1 = s1.indexOf('a');", "g1 = s1.indexOf(\"a\", 2);", "s2 = s1.substring(2);",
               "s2 = s1.substring(1, 4);", "if (s1 == s2) g1++;", "if (s1 == \"on\") g1++;", "if (s1.equals(s2)) g1++;", "s1.trim();",
               "s1.toUpperCase();", "s1.toLowerCase();", "s1.replace(\"a\", \"b\");", "s1.replace('a', 'b');", "g1 = s1.charAt(2);",
               "g1 = s1[a];", "s1.setCharAt(1, 'x');", "if (s1.startsWith(\"ab\")) g1++;", "if (s1.endsWith(\"cd\")) g1++;", "s1.reserve(50);",
               "s1 = Serial.readString();", "s1 = Serial.readStringUntil('\\n');", "s2 = String(g1);", "s2 = String(g1, HEX);", "s2 = String(f1, 2);",
               "s2 = String(l1);", "s1.concat(g1);", "s1.concat(\"zz\");", "f1 = s1.toFloat();", "if (s1 < s2) g1++;", "g1 = s1.lastIndexOf('b');",
               "g1 = s1.compareTo(s2);", "if (s1.equalsIgnoreCase(s2)) g1++;", "s1.remove(2);", "s1.toCharArray(buf, 10);", "Serial.println(s1 + s2);",
               "s2 = String('c');", "s2 = String((unsigned long)u1);", "s1 += u1;", "s1 += f1;", "s1 += s2;"],
    "math": ["f1 = {F};", "f2 = {F};", "l1 = {L};", "u1 = {L};", "g1 = {I};", "g1 = g1 / 3;", "g1 = g1 % 10;", "g2 = (unsigned)g1 / 7;", "l1 = l1 / {I};",
             "l1 = (long)a * b;", "u1 = (unsigned long)(unsigned)a * (unsigned)b;", "g1 = (int)f1;", "u1 = (unsigned long)f2;", "if (f1 > f2) g1 = 1;",
             "if (f1 < 2.0) g1 = 1;", "if (f1 >= 1) g2 = 1;", "if (f1 == f2) g1 = 0;", "f1 = sin(f2);", "f1 = pow(f2, 2);", "f1 = log(f2);", "f1 = atan2(f1, f2);",
             "f1 = cos(f2) * 100;", "f1 = floor(f2);", "g1 = round(f1);", "f1 = fabs(f2);", "f1 = exp(f1);", "f1 = u1;", "f1 = l1;", "f1 = g1;",
             "g1 = strlen(buf);", "strcpy(buf, \"hey\");", "g1 = strcmp(buf, \"on\");", "g1 = atoi(buf);", "memset(buf, 0, 16);", "itoa(g1, buf, 10);",
             "g1 = (byte)a / 10; g2 = (byte)a % 10;", "g1 = abs(g1);", "g1 = isDigit(g1);", "g1 = isAlpha(g1);", "g1 = toupper(g1);",
             "g1 = isPunct(g1); g2 = isUpperCase(g1);", "g1 = isAlphaNumeric(g1); g2 = isSpace(g1);", "g1 = isHexadecimalDigit(g1); g2 = isControl(g1);",
             "g1 = isLowerCase(g1); g2 = isGraph(g1);", "g1 = isPrintable(g1); g2 = isWhitespace(g1);", "l1 = labs(l1);", "l1 = atol(buf);", "l1 *= l1;", "u1 *= 1000;"],
    "eeprom": ["EEPROM.write({I}, {I});", "g1 = EEPROM.read({I});", "EEPROM.update({I}, g1);", "EEPROM.put(10, l1);", "EEPROM.get(10, l1);", "g2 = EEPROM.length();"],
    "spi": ["SPI.begin();", "g1 = SPI.transfer(g2);", "SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));", "SPI.endTransaction();"],
    "wire": ["Wire.beginTransmission({I});", "Wire.write(g1);", "g1 = Wire.endTransmission();", "Wire.requestFrom(8, 2);", "g1 = Wire.available();", "g1 = Wire.read();", "Wire.write(buf, 3);", "Wire.write(\"x\");"],
}


def sketch(seed):
    r = random.Random(seed)
    pick = lambda t: re.sub(r"\{([PIVFLS])\}", lambda m: r.choice({"P": PIN, "I": INT, "V": VAL, "F": FLT, "L": LNG, "S": STR}[m[1]]), t).replace("{{", "{").replace("}}", "}")
    kinds = r.sample(list(S), r.randint(1, 5))
    if r.random() < .5 and "digital" not in kinds:
        kinds.append("digital")
    ser = any(k in ("print", "read", "string") for k in kinds)
    pool = []
    for k in kinds:
        m = r.sample(S[k], min(len(S[k]), r.randint(1, 9)))
        pool += m + ([r.choice(m)] * r.randint(0, 3))
    body = [pick(r.choice(pool)) for _ in range(r.randint(3, 40))]
    inc = "".join(f"#include <{h}.h>\n" for k, h in (("eeprom", "EEPROM"), ("spi", "SPI"), ("wire", "Wire")) if k in kinds)
    n = r.randint(0, 2)
    glob = "volatile int a, b; int g1, g2; long l1; unsigned long u1; float f1, f2; int arr[4]; byte pins[4] = {2, 3, 4, 5};\nchar buf[20]; char ch; byte arr2[4];\n"
    glob += "String s1, s2;\n" if "string" in kinds else ""
    glob += "void u_isr() { a++; }\n"
    funs = "".join(f"void __attribute__((noinline)) u_f{i}(int a, int b) {{\n{' '.join(pick(r.choice(pool)) for _ in range(r.randint(2, 12)))}\n}}\n" for i in range(n))
    begin = (f"Serial.begin({r.choice((9600, 115200, 57600, 19200, 38400, 4800, 31250))});" if ser else "")
    if ser and r.random() < .1:
        begin += " Serial.begin(l1);"
    if "wire" in kinds:
        begin += " Wire.begin();"
    k = r.randint(0, len(body) // 3)
    calls = " ".join(f"u_f{i}(g1, {j});" for i in range(n) for j in range(r.randint(1, 2)))
    ev = "void serialEvent() { while (Serial.available()) g1 = Serial.read(); }\n" if ser and r.random() < .15 else ""
    return f"{inc}{glob}{ev}{funs}void setup() {{ {begin} {' '.join(body[:k])} }}\nvoid loop() {{\n{chr(10).join(body[k:])}\n{calls} }}\n"


def base(n):
    return re.sub(r"\.(constprop|isra|part|lto_priv|cold)(\.\d+)?", "", n)


def dwarf_params(elf):
    from elftools.dwarf.locationlists import LocationParser, LocationExpr
    from elftools.dwarf.descriptions import describe_DWARF_expr, set_global_machine_arch
    dw = elf.get_dwarf_info(relocate_dwarf_sections=False)
    lp = LocationParser(dw.location_lists())
    out = {}

    def org(d):
        while True:
            for k in ("DW_AT_abstract_origin", "DW_AT_specification"):
                if k in d.attributes:
                    n = d.get_DIE_from_attribute(k)
                    break
            else:
                return d
            if "DW_AT_name" in d.attributes and "DW_AT_type" in d.attributes:
                return d
            d = n

    def tname(d, depth=0):
        if "DW_AT_type" not in d.attributes:
            return "void", 0
        t = d.get_DIE_from_attribute("DW_AT_type")
        nm = t.attributes["DW_AT_name"].value.decode() if "DW_AT_name" in t.attributes else None
        size = t.attributes["DW_AT_byte_size"].value if "DW_AT_byte_size" in t.attributes else None
        if t.tag in ("DW_TAG_pointer_type", "DW_TAG_reference_type"):
            return tname(t)[0] + "*", 2
        if t.tag in ("DW_TAG_const_type", "DW_TAG_volatile_type", "DW_TAG_typedef"):
            n2, s = tname(t)
            return n2, s
        if t.tag == "DW_TAG_subroutine_type":
            return "fn", 0
        if t.tag == "DW_TAG_enumeration_type":
            return "int", size
        return nm or t.tag, size

    for cu in dw.iter_CUs():
        for d in cu.iter_DIEs():
            if d.tag != "DW_TAG_subprogram" or "DW_AT_low_pc" not in d.attributes:
                continue
            lo = d.attributes["DW_AT_low_pc"].value
            ps = []
            for c in d.iter_children():
                if c.tag != "DW_TAG_formal_parameter":
                    continue
                o = org(c)
                nm = o.attributes["DW_AT_name"].value.decode() if "DW_AT_name" in o.attributes else "?"
                ty, sz = tname(o)
                p = {"n": nm, "t": ty, "w": sz}
                if "DW_AT_const_value" in c.attributes:
                    v = c.attributes["DW_AT_const_value"].value
                    p["c"] = int.from_bytes(bytes(v), "little") if isinstance(v, (list, bytes)) else v
                elif "DW_AT_location" in c.attributes:
                    l = lp.parse_from_attribute(c.attributes["DW_AT_location"], cu["version"], c)
                    ex = None
                    if isinstance(l, LocationExpr):
                        ex = l.loc_expr
                    elif l:
                        ex = l[0].loc_expr
                    if ex:
                        from elftools.dwarf.dwarf_expr import DWARFExprParser
                        ops = DWARFExprParser(dw.structs).parse_expr(ex)
                        regs = []
                        for q in ops:
                            m = re.match(r"DW_OP_reg(\d+)$", q.op_name)
                            if m:
                                regs.append(int(m[1]))
                        if regs:
                            if len(regs) == 1 and sz and sz > 1:
                                regs = [regs[0] + i for i in range(sz)]
                            p["r"] = regs
                        elif ops and ops[0].op_name == "DW_OP_addr":
                            p["addr"] = ops[0].args[0]
                        elif ops and ops[0].op_name.startswith("DW_OP_lit"):
                            p["c"] = int(ops[0].op_name[9:])
                        elif ops and "const" in ops[0].op_name:
                            p["c"] = ops[0].args[0]
                ps.append(p)
            o = org(d)
            out[lo] = {"params": ps, "ret": tname(o)}
    return out


SKIP = re.compile(r"__vector|__ctors|__dtors|__trampolines|__bad_int|_*exit|__do_|__init|_etext|__progmem|__stop|\\.L|__data|__text|_end")


def harvest(path):
    from elftools.elf.elffile import ELFFile
    elf = ELFFile(open(path, "rb"))
    text = elf.get_section_by_name(".text")
    code, base_a = text.data(), text["sh_addr"]
    st = elf.get_section_by_name(".symtab")
    fn, data, flash, labels = {}, [], {}, {}
    ti = [i for i, s in enumerate(elf.iter_sections()) if s.name == ".text"][0]
    for s in st.iter_symbols():
        v, n, t = s["st_value"], s.name, s["st_info"]["type"]
        if not n or t in ("STT_SECTION", "STT_FILE"):
            continue
        if s["st_shndx"] == ti:
            if t == "STT_FUNC" and s["st_size"]:
                fn[v] = (n, s["st_size"])
            elif t == "STT_NOTYPE" and not SKIP.match(n):
                labels[v] = n
            else:
                flash.setdefault(v, (n, s["st_size"]))
        elif v >= 0x800100 and t == "STT_OBJECT":
            data.append((v - 0x800000, s["st_size"], n))
    data.sort()
    marks = sorted({s["st_value"] for s in st.iter_symbols() if s["st_shndx"] == ti} | {text["sh_addr"] + text["sh_size"]})
    for v, n in labels.items():      # hand-written assembler: no sizes, so run up to the next label
        if v not in fn:
            nx = next((m for m in marks if m > v), v)
            if nx - v >= 4:
                fn[v] = (n, nx - v)

    def dsym(a):
        for v, z, n in data:
            if v <= a < v + z:
                return base(n), a - v
        return None

    def fsym(a):
        for v, (n, z) in fn.items():
            if v <= a < v + z:
                return base(n), a - v
        for v, (n, z) in flash.items():
            if z and v <= a < v + z or v == a:
                return base(n), a - v
        return None

    rel = {}
    rs = elf.get_section_by_name(".rela.text")
    names = {v: k for k, v in __import__("elftools.elf.enums", fromlist=["x"]).__dict__.get("ENUM_RELOC_TYPE_AVR", {}).items() if isinstance(v, int)}
    syms = list(st.iter_symbols())
    for r in rs.iter_relocations():
        rel[r["r_offset"]] = (r["r_info_type"], syms[r["r_info_sym"]]["st_value"] + r["r_addend"])
    dp = dwarf_params(elf)
    out = {}
    for v, (n, z) in fn.items():
        if n in ("main", "setup", "loop", "serialEvent", "__vector_default") or n.startswith("_Z3u_f") or n.startswith("_Z5u_is") or "u_f" in n or "u_isr" in n or n.startswith("_GLOBAL__"):
            continue
        toks, a, ok = [], v, True
        while a < v + z:
            i = decode(code, a)
            if i is None:
                ok = False
                break
            A, B = i.a, i.b
            rt = rel.get(a) or (rel.get(a + 2) if i.size == 4 else None)
            if i.op in ("call", "jmp", "rcall", "rjmp") or i.op in BRANCHES:
                if v <= i.a < v + z:
                    A = i.a - v
                else:
                    s = fsym(i.a)
                    A = ["F", *(s or ("?", 0))]
            elif rt:
                ty, val = rt
                val &= 0xFFFFFF
                if i.op in ("lds", "sts"):
                    s = dsym(val & 0xFFFF)
                    if s:
                        B = ["D", *s]
                elif i.op in ("ldi", "subi", "sbci", "cpi"):
                    # 6 LO8 7 HI8 9 LO8_NEG 10 HI8_NEG 12 LO8_PM 13 HI8_PM 15.. _PM_NEG 24 LO8_GS 25 HI8_GS
                    part = "lo" if ty in (6, 9, 12, 15, 24) else "hi" if ty in (7, 10, 13, 16, 25) else None
                    if part:
                        if val >= 0x800000 or False:
                            s, k = dsym(val & 0xFFFF), "D"
                        else:
                            s, k = fsym(val), "F"
                        if s:
                            B = [k, *s, part, int(ty in (9, 10, 15, 16)), int(ty in (12, 13, 15, 16, 24, 25))]
                        elif val >= 0x800100:
                            B = ["?"]
            toks.append([i.op, A, B])
            a += i.size
        if not ok:
            continue
        info = dp.get(v, {})
        for p in info.get("params", []):
            if "addr" in p:
                q = p.pop("addr")
                s = dsym(q & 0xFFFF) if q >= 0x800000 else fsym(q)
                p["s"] = list(s) if s else None
        k = json.dumps(toks)
        out[(base(n), k)] = {"name": base(n), "size": z, "toks": toks, **info}
    return out


def job(a):
    seed, wd = a
    d = Path(wd) / str(seed)
    try:
        if not (d / "fw.elf").exists():
            build.build("t.ino", d, sketch(seed), ["-Wl,-q"])
        return harvest(d / "fw.elf"), None
    except build.BuildError as e:
        return {}, f"{seed}: " + next((l for l in str(e).splitlines() if "error" in l or "overflow" in l), str(e)[-300:])


SIGS = Path(__file__).parent.parent / "unflash/sigs.json"


def save(sigs):
    SIGS.write_text("[" + ",\n".join(json.dumps(s, separators=(",", ":")) for s in tidy(sigs)) + "]\n")


def tidy(sigs):
    """Assembly routines carry no size, so what follows them in memory got recorded as well: cut each one off at its own end.
    Branches into the middle of a neighbour only say what the linker put next door."""
    size = lambda t: 4 if t[0] in ("call", "jmp", "lds", "sts") else 2
    out = {}
    for x in sigs:
        toks = x["toks"]
        a = far = 0
        for n, t in enumerate(toks):
            if (t[0].startswith("br") or t[0] in ("jmp", "rjmp")) and isinstance(t[1], int):
                far = max(far, t[1])
            a += size(t)
            if t[0] in ("sbrc", "sbrs", "sbic", "sbis", "cpse") and n + 1 < len(toks):
                far = max(far, a + size(toks[n + 1]))
            own = isinstance(t[1], list) and t[1][1].startswith((x["name"], "__prologue_saves__"))     # these come back
            if t[0] in ("ret", "reti", "jmp", "rjmp", "ijmp") and far < a and not own:
                break
        toks = [[t[0], ["F", "?", 0], *t[2:]] if t[0].startswith("br") and isinstance(t[1], list) and t[1][2] else t for t in toks[:n + 1]]
        y = {**x, "toks": toks, "size": a}
        k = json.dumps([y["name"], toks, y.get("params"), y.get("ret")])
        if k in out:
            out[k]["seen"] = out[k].get("seen", 1) + y.get("seen", 1)
        else:
            out[k] = y
    return list(out.values())


if __name__ == "__main__":
    if sys.argv[1:] == ["--tidy"]:
        save(json.loads(SIGS.read_text()))
        sys.exit()
    n, wd = int(sys.argv[1]), sys.argv[2]
    build.core_archive()
    for l in build.LIBS:
        build.objs_for("lib_" + l, build.CORE / "libraries" / l / "src", ["Wire", "SPI", "SoftwareSerial", "EEPROM"])
    db, errs = {}, []
    with ProcessPoolExecutor(4) as ex:
        for r, e in ex.map(job, [(i, wd) for i in range(n)], chunksize=4):
            for k, v in r.items():
                db.setdefault(k, v)["seen"] = db.get(k, {}).get("seen", 0) + 1
            if e:
                errs.append(e)
    out = sorted(db.values(), key=lambda s: (-s["size"], s["name"]))
    save(out)
    print(len(out), "signatures,", len({s["name"] for s in out}), "functions,", len(errs), "failed builds")
    print("\n".join(errs[:8]))
