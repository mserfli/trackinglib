#!/usr/bin/env bash
#
# Verify that repository headers have unique, VS Code-compatible GUID guards.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${REPO_ROOT}"

python3 - <<'PY'
import os
import re
import subprocess
from pathlib import Path

HEADER_SUFFIXES = {".h", ".hpp", ".hh", ".hxx", ".h++"}
GUID = r"[A-F][0-9A-F]{7}_[0-9A-F]{4}_4[0-9A-F]{3}_[89AB][0-9A-F]{3}_[0-9A-F]{12}"
DIRECTIVE = re.compile(r"\s*#\s*(\w+)")
# Keep quoted strings intact and preserve line numbers when removing comments.
COMMENTS_AND_STRINGS = re.compile(r"""//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'""", re.DOTALL)


def remove_comment(match):
    """Replace comments with whitespace while preserving their line breaks."""
    token = match[0]
    return re.sub(r"[^\n]", " ", token) if token.startswith("/") else token


def check_guard(source):
    """Return the guard macro and any structural or format errors."""
    lines = source.splitlines()
    code = COMMENTS_AND_STRINGS.sub(remove_comment, source).splitlines()
    significant = [index for index, line in enumerate(code) if line.strip()]
    opening = re.fullmatch(r"\s*#\s*ifndef\s+(\w+)\s*", code[significant[0]]) if significant else None
    if not opening:
        return None, ["header must begin with an #ifndef guard"]

    macro = opening[1]
    errors = []
    if not re.fullmatch(GUID, macro):
        errors.append(f"{macro} does not match the GUID format")
    if len(significant) < 2 or not re.fullmatch(r"\s*#\s*define\s+" + macro + r"\s*", code[significant[1]]):
        errors.append(f"expected #define {macro} immediately after #ifndef")

    depth = 1
    for index in significant[1:]:
        directive = DIRECTIVE.match(code[index])
        if not directive:
            continue
        keyword = directive[1]
        if keyword in {"if", "ifdef", "ifndef"}:
            depth += 1
        elif keyword == "endif":
            depth -= 1
            if depth == 0:
                if index != significant[-1]:
                    errors.append("found code after the outer #endif")
                if not re.fullmatch(r"\s*#\s*endif\s*//\s+" + macro + r"\s*", lines[index]):
                    errors.append(f"expected closing #endif // {macro}")
                break
        elif depth == 1 and keyword in {"else", "elif", "elifdef", "elifndef"}:
            errors.append("outer include guard must have no alternate branch")
    if depth:
        errors.append("missing outer #endif")
    return macro, errors


tracked_files = subprocess.check_output(
    ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"]
)
headers = sorted({
    Path(os.fsdecode(name))
    for name in tracked_files.split(b"\0")
    if Path(os.fsdecode(name)).suffix.lower() in HEADER_SUFFIXES
})
guards = {}
failed = 0
for header in headers:
    try:
        macro, errors = check_guard(header.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeError) as error:
        macro, errors = None, [str(error)]
    if macro in guards:
        errors.append(f"guard {macro} is also used by {guards[macro]}")
    elif macro is not None:
        guards[macro] = header
    if errors:
        failed += 1
        for error in errors:
            print(f"{header}: {error}")

print(f"Checked {len(headers)} headers. {failed} failed.")
raise SystemExit(1 if failed or not headers else 0)
PY
