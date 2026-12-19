#!/usr/bin/env python3
"""Patch picamera2 on Ubuntu so importing it doesn't require kms++ (DRM preview).

Ubuntu's apt archive has no python3-kms++ package, and picamera2 imports
picamera2.previews.drm_preview unconditionally, which needs the `kms`/`pykms`
module. We replace that import with a harmless stub; the DRM preview is only
needed when showing a local window on the Pi's own display.

Run with the system Python (as root, since picamera2 is installed system-wide):
    sudo /usr/bin/python3 patch_picamera2.py
"""
import importlib.util
import os
import sys

STUB = '''from .null_preview import NullPreview as _NullPreview


class DrmPreview(_NullPreview):
    """Stub: DRM preview disabled (kms++ not available on Ubuntu)."""

    def __init__(self, *args, **kwargs):
        pass


def list_devices():
    return []'''


def main():
    spec = importlib.util.find_spec("picamera2")
    if spec is None or not spec.origin:
        sys.exit("picamera2 not found for this Python interpreter")
    init_py = os.path.join(os.path.dirname(spec.origin), "previews", "__init__.py")
    if not os.path.exists(init_py):
        sys.exit("not found: %s" % init_py)

    with open(init_py, "r", encoding="utf-8") as f:
        src = f.read()

    if "Stub: DRM preview disabled" in src:
        print("already patched:", init_py)
        return

    lines = src.splitlines(keepends=True)
    out = []
    replaced = False
    for line in lines:
        if not replaced and line.startswith("from .drm_preview import"):
            out.append(STUB + "\n")
            replaced = True
        else:
            out.append(line)

    if not replaced:
        sys.exit("unexpected content in %s: drm_preview import line not found" % init_py)

    with open(init_py, "w", encoding="utf-8") as f:
        f.write("".join(out))
    print("patched:", init_py)


if __name__ == "__main__":
    main()
