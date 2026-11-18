---
name: cpp-include-guard
description: Generate VS Code compatible GUID include guards for new or explicitly selected trackinglib .h and .hpp files. Use when asked for the C/C++ Include Guard command or UUID-style guards.
---

Use one distinct guard for each header, including each half of a declaration and
definition pair. Keep existing guards when editing a header unless the request
calls for replacing them.

In a VS Code editor session, use **Insert or Update C/C++ Include Guard**
(`extension.updateIncludeGuard`) from `akiramiyakoda.cppincludeguard`.
The `C/C++ Include Guard.Macro Type` setting should be `GUID`, the extension
default. If choosing the closing comment style, use `Line` to match trackinglib.

From a terminal, run `python3 .codex/skills/cpp-include-guard/scripts/generate.py`
from the repository root. The script prints one macro in the extension's
default GUID format. It generates a random UUID v4 with an uppercase letter
as the first character and underscores between groups. The macro is independent
of the file path and contents.

Use the generated identifier in the opening `#ifndef` and `#define`, and in
the closing `#endif // <identifier>` comment. Check those three lines refer to
the same identifier and that each requested header has its own guard.
