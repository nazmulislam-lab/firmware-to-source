"""Draws docs/demo.gif from a real run: python3 tools/demo_gif.py   (needs Pillow)"""
import re
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).parent.parent
sys.path.insert(0, str(ROOT))
from unflash import build                      # noqa: E402
from unflash.__main__ import LEVELS, source   # noqa: E402

W, H, PAD, LH = 1120, 700, 28, 21
FONT = next(p for p in ("/usr/share/fonts/truetype/jetbrains-mono/JetBrainsMono-Regular.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf") if Path(p).exists())
F, FB = ImageFont.truetype(FONT, 15), ImageFont.truetype(FONT, 22)
BG, FG, DIM, GREEN, BLUE, ORANGE = "#12161c", "#d6dde6", "#77828f", "#7ee787", "#79c0ff", "#ffa657"
WORDS = re.compile(r'(//.*|"[^"]*"|\b(?:void|int|unsigned|long|const|byte|if|return|float)\b|\b\d[\w.]*\b|\b\w+(?=\())')


def page(title, sub=""):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.text((PAD, 20), title, font=FB, fill=FG)
    d.text((PAD, 52), sub, font=F, fill=DIM)
    return im, d


def code(d, x, y, line):
    for part in WORDS.split(line):
        c = FG
        if part.startswith("//"):
            c = DIM
        elif part.startswith('"'):
            c = GREEN
        elif re.fullmatch(r"\d[\w.]*", part):
            c = ORANGE
        elif WORDS.fullmatch(part):
            c = BLUE
        d.text((x, y), part, font=F, fill=c)
        x += d.textlength(part, font=F)


def main():
    ino = ROOT / "tests/sketches/Knob.ino"
    with tempfile.TemporaryDirectory() as t:
        fw = build.build(ino, t)
        hexed = fw.read_text().splitlines()
        level, text, remark, cov = source(fw)
    assert level in ("identical", "same"), remark
    frames, times = [], []

    def add(im, ms):
        frames.append(im.quantize(64, dither=Image.Dither.NONE))
        times.append(ms)
    rows = (H - 110) // LH
    for k in range(0, 30, 3):
        im, d = page("This is all that is left of an Arduino sketch.", "The machine code inside the chip. The source is lost.")
        for i, l in enumerate(hexed[k:k + rows]):
            d.text((PAD, 96 + i * LH), l + "   " + hexed[(k + i + 60) % len(hexed)], font=F, fill=DIM)
        add(im, 1500 if not k else 130)
    cmd = "$ python3 -m unflash source knob.hex"
    for n in range(2, len(cmd) + 1, 2):
        im, d = page("Turn it back into a sketch.", "Runs on your own computer. No AI model involved.")
        d.text((PAD, 110), cmd[:n] + "_", font=F, fill=FG)
        add(im, 60)
    im, d = page("Turn it back into a sketch.", "Runs on your own computer. No AI model involved.")
    d.text((PAD, 110), cmd, font=F, fill=FG)
    d.text((PAD, 140), "rebuilding and comparing", font=F, fill=DIM)
    add(im, 900)
    mine, theirs = [l for l in ino.read_text().splitlines()], text.splitlines()
    for n in range(1, len(theirs) + 1):
        im, d = page("What came back, next to what was lost.", "Names and comments are never stored in a chip. The logic is.")
        d.text((PAD, 92), "recovered from the machine code", font=F, fill=GREEN)
        d.text((W // 2 - 20, 92), "the original, for comparison", font=F, fill=DIM)
        for i, l in enumerate(theirs[:n]):
            code(d, PAD, 122 + i * 19, l)
        for i, l in enumerate(re.sub(r"//.*", "", l) if len(l) > 62 else l for l in mine):
            d.text((W // 2 - 20, 122 + i * 19), l, font=F, fill="#5b6571")
        if n == len(theirs):
            ran = 100 * cov[0] // cov[1]
            d.text((PAD, H - 62), "Rebuilt and run side by side with the original in a simulator: pins and serial matched.", font=F, fill=GREEN)
            d.text((PAD, H - 38), f"The comparison exercised {ran}% of the program. The rest is translated but not checked.", font=F, fill=DIM)
        add(im, 90 if n < len(theirs) else 6000)
    out = ROOT / "docs/demo.gif"
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=times, loop=0, optimize=True)
    print(out, out.stat().st_size // 1024, "KB", len(frames), "frames", LEVELS[level])


if __name__ == "__main__":
    main()
