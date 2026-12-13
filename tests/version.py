"""Check the version displayed by 01_ModuleCatalog against the Arduino package."""
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
version = re.search(r"^version=(.+)$", (root / "library.properties").read_text(), re.M)[1]
macros = dict(re.findall(r'^#define NIUSBUS_VERSION_(\w+) "?(\d[.\d]*)"?$',
                         (root / "src/niusbus/Core.h").read_text(), re.M))
assert macros["STRING"] == version
assert ".".join(macros[key] for key in ("MAJOR", "MINOR", "PATCH")) == version
