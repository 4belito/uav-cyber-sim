"""
Shared setup for the enum generators in `tools/`.

`simulator/helpers/codegen.py` is loaded straight from its file rather than
imported, so a generator never imports the `simulator` package, whose enums it
may be in the middle of rewriting.
"""

from __future__ import annotations

import importlib.util
import os
import re

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARDUPILOT_HELPERS = os.path.join(REPO_ROOT, "simulator", "helpers", "ardupilot")
MAVLINK_HELPERS = os.path.join(
    REPO_ROOT, "simulator", "helpers", "connections", "mavlink"
)

_codegen_path = os.path.join(REPO_ROOT, "simulator", "helpers", "codegen.py")
_spec = importlib.util.spec_from_file_location("codegen", _codegen_path)
assert _spec is not None and _spec.loader is not None
_codegen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_codegen)  # type: ignore[union-attr]
make_docstring = _codegen.make_docstring
write_init_file = _codegen.write_init_file


def existing_enum_names(enums_dir: str) -> list[str]:
    """Parse class names from enums/__init__.py without importing the module."""
    init_path = os.path.join(enums_dir, "__init__.py")
    if not os.path.exists(init_path):
        return []
    with open(init_path) as f:
        return re.findall(r"^from \.\w+ import (\w+)", f.read(), re.MULTILINE)


def write_source(outfile: str, code: str, label: str) -> None:
    """Write generated source to `outfile` (creating its folder) and report it."""
    os.makedirs(os.path.dirname(outfile), exist_ok=True)
    with open(outfile, "w") as f:
        f.write(code)
    print(f"✅ {label} written to {outfile}")
