#!/usr/bin/env python3
"""Merge FarmPi camera updates INTO an existing app.py, in order.

The deployed app.py on FarmPi can be newer than the copy in Git (tank history,
fault states, ...), so this never replaces the file. Each update only changes
the exact pieces it was written for. If any piece of an update does not match,
that update and the ones after it are skipped and the file keeps everything
applied before it. A merged file must compile before it is written.

Usage: python3 apply_camera_update.py /opt/farm-dashboard/app.py
Exit codes: 0 = all updates present, 2 = an update did not match.
"""
import json
import py_compile
import sys
import tempfile
from pathlib import Path

UPDATES = ["camera_update_hunks.json", "ptz_update_hunks.json"]  # applied in this order


def compiles(text):
    with tempfile.NamedTemporaryFile("w", suffix=".py", delete=False, encoding="utf-8") as tmp:
        tmp.write(text)
    try:
        py_compile.compile(tmp.name, doraise=True)
        return None
    except py_compile.PyCompileError as error:
        return str(error)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def main():
    target = Path(sys.argv[1] if len(sys.argv) > 1 else "/opt/farm-dashboard/app.py")
    here = Path(__file__).parent
    text = target.read_text(encoding="utf-8")
    original = text
    status = 0

    for filename in UPDATES:
        update = json.loads((here / filename).read_text(encoding="utf-8"))
        name, marker, hunks = update["name"], update["marker"], update["hunks"]
        if marker in text:
            print(f"[{name}] already present.")
            continue
        problems = []
        for number, hunk in enumerate(hunks, 1):
            count = text.count(hunk["old"])
            if count != 1:
                first = next((l.strip() for l in hunk["old"].splitlines() if l.strip()), "")
                problems.append(f"  piece {number}: found {count} times (starts: {first[:70]!r})")
        if problems:
            print(f"[{name}] does NOT match {target}; not applied:")
            print("\n".join(problems))
            status = 2
            break
        candidate = text
        for hunk in hunks:
            candidate = candidate.replace(hunk["old"], hunk["new"], 1)
        error = compiles(candidate)
        if error:
            print(f"[{name}] merged file failed to compile; not applied:\n{error}")
            status = 2
            break
        text = candidate
        print(f"[{name}] merged ({len(hunks)} pieces).")

    if text != original:
        target.write_text(text, encoding="utf-8")
    return status


if __name__ == "__main__":
    sys.exit(main())
