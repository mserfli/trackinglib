---
name: clang-tidy-autofix
description: Run and review clang-tidy automatic fixes after creating or updating trackinglib C++ code. Use for a focused pass on changed files or when asked to auto-fix uncommitted C++ changes.
---

1. Select the changed C++ paths. For all uncommitted code, use the union of the
   tracked diff against HEAD and untracked files. Exclude deleted paths.
2. Use the checked-in `.clang-tidy` and real CMake compilation commands. For
   headers, analyze standalone wrappers and callers that instantiate changed
   templates. Include applicable production, TEST_BUILD and NDEBUG commands.
3. Copy the current source to an isolated directory and run `clang-tidy --fix`
   there against the corresponding compilation database. Restrict diagnostics
   to selected files with `--header-filter` and `--line-filter`. Serialize runs
   that can edit the same header. Keep logs with the applied fix diagnostics.
   Address missing includes or invalid compile commands before retrying.
4. Compare the scratch changes with the starting source and apply only reviewed
   fixes to the workspace. Check temporary lifetimes and reference wrappers,
   overload resolution, numerical evaluation order, visibility of template
   definitions, and C++17 support. Omit fixes that change behavior or remove
   required includes. Preserve the index unless staging is requested.
5. Format the accepted changes, rerun the relevant analysis without `--fix`,
   and run the applicable builds, tests and standalone checks. Report the scope,
   rejected fixes and remaining diagnostics. The separate full inventory in
   AGENTS.md applies when the user requests full clang-tidy validation.
