# Require clang-format in Build and Test

## Decision

Run one `clang-format` job in the Build and Test workflow on pushes and pull requests targeting `main`. Require the job to pass before merging into `main` through GitHub branch rules.

Use clang-format 18 to match the CI toolchain and apply the repository’s `.clang-format` rules to every Git-tracked `.cpp`, `.h`, and `.hpp` file, including library headers, tests, and examples.

```bash
git ls-files -z -- '*.cpp' '*.h' '*.hpp' | xargs -0 clang-format-18 --dry-run --Werror --
```

The command reports formatting violations and exits with a failure status without editing files or generating a repository diff.

## Enforcement

The required check applies to the tree GitHub evaluates for merging. Formatting before each local commit remains a contributor responsibility.
