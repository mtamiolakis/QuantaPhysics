"""Changes Quanta's version everywhere it's written, or checks that all places match.

    python Tools/bump_version.py 0.9.1            Change the version.
    python Tools/bump_version.py --check          Check that every place has the version in Version.h.
    python Tools/bump_version.py --check v0.9.1   Also check that it's this version, with or without the v.

Version.h has the real version. CMakeLists.txt reads it from there, so it isn't in the list.
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VERSION_H = "Quanta/src/Quanta/Diagnostics/Version.h"

# The major, minor and patch defines.
PARTS = [(VERSION_H, rf"(#define QT_VERSION_{part}\s+)(\d+)") for part in ("MAJOR", "MINOR", "PATCH")]

# The places with the whole version, as (file, pattern). The version is the second group.
PLACES = [
    ("docs/Doxyfile", r"(PROJECT_NUMBER\s*=\s*)(\d+\.\d+\.\d+)"),
    ("docs/pages/01_getting_started.md", r"(GIT_TAG\s+v)(\d+\.\d+\.\d+)"),
    ("README.md", r"(GIT_TAG\s+v)(\d+\.\d+\.\d+)"),
    ("README.md", r"(Quanta is at version )(\d+\.\d+\.\d+)"),
]


def read(path):
    # Bytes, so the line endings stay as they are.
    return (ROOT / path).read_bytes().decode("utf-8")


def find(path, text, pattern):
    matches = list(re.finditer(pattern, text))
    if len(matches) != 1:
        sys.exit(f"{path}: expected one match for '{pattern}', found {len(matches)}. Update Tools/bump_version.py if the text changed.")
    return matches[0]


def current_version():
    text = read(VERSION_H)
    return ".".join(find(VERSION_H, text, pattern)[2] for _, pattern in PARTS)


def parse(version):
    match = re.fullmatch(r"v?((?:0|[1-9]\d*)\.(?:0|[1-9]\d*)\.(?:0|[1-9]\d*))", version)
    if not match:
        sys.exit(f"'{version}' isn't a version like 0.9.1")
    return match[1]


def check(expected):
    version = current_version()
    errors = []

    if expected and expected != version:
        errors.append(f"{VERSION_H}: {version}, expected {expected}")

    for path, pattern in PLACES:
        found = find(path, read(path), pattern)[2]
        if found != version:
            errors.append(f"{path}: {found}, but Version.h has {version}")

    if errors:
        sys.exit("\n".join(errors))
    print(f"Every place has version {version}")


def bump(version):
    old = current_version()
    changes = list(zip(PARTS, version.split("."))) + [(place, version) for place in PLACES]

    # Nothing is written until every place was found.
    texts = {}
    for (path, pattern), value in changes:
        text = texts.get(path) or read(path)
        match = find(path, text, pattern)
        texts[path] = text[:match.start(2)] + value + text[match.end(2):]

    for path, text in texts.items():
        (ROOT / path).write_bytes(text.encode("utf-8"))
        print(f"Updated {path}")
    print(f"{old} -> {version}")


def main():
    args = sys.argv[1:]
    if args and args[0] == "--check" and len(args) <= 2:
        check(parse(args[1]) if len(args) == 2 else None)
    elif len(args) == 1 and not args[0].startswith("-"):
        bump(parse(args[0]))
    else:
        sys.exit(__doc__.strip())


if __name__ == "__main__":
    main()
