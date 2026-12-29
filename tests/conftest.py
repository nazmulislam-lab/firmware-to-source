import shutil
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent))
from unflash import build, check                    # noqa: E402

SKETCHES = Path(__file__).parent / "sketches"


@pytest.fixture(scope="session")
def fw(tmp_path_factory):
    """Builds a test sketch, or any text, and returns the HEX file."""
    if not shutil.which("avr-gcc") or not (build.CORE / "cores/arduino/Arduino.h").exists():
        pytest.skip("needs avr-gcc and the Arduino core: python3 -m unflash setup")
    done = {}

    def make(name, text=None):
        k = name, text
        if k not in done:
            d = tmp_path_factory.mktemp(name)
            done[k] = build.build(SKETCHES / f"{name}.ino", d, text)
        return done[k]
    return make
