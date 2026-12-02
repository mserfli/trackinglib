# Run clang-tidy in Build and Test

The design is accepted. Require the aggregate check in GitHub's branch rules after verifying the workflow and artifact download on a PR.

## Agreed decisions

- Run clang-tidy in a dedicated matrix in the `Build and Test` workflow for both C++17 and C++20 with Clang, each in Debug and Release. Let all four analysis jobs finish when one fails.
- Use Ubuntu 24.04 and versioned Clang 18 packages in the development image and CI. The analyzer and replay runner use the versioned executable names.
- Analyze repository tests, examples, and the standalone header checks for `include/trackingLib/`. Exclude fetched dependency sources from the analysis inputs.
- Use the checks defined in [`.clang-tidy`](../../.clang-tidy). Its `WarningsAsErrors: "*"` setting makes every reported warning from an enabled check fail the analysis.
- Publish an artifact for each failed analysis configuration with a JSON report and the original log. Record the analyzed revision, tool versions, configuration, diagnostic locations and check names, and the affected compilation entries. Use repository-relative source paths and paths relative to the build directory for generated files.
- Let the local runner regenerate the compilation database for one configuration and rerun affected compilation entries. A developer can also use this runner independently of the fix skill.

The [remediation summary](../../plans/archive/clang-tidy-final-summary.md) records clean results for the four configurations. The [verification ledger](../../plans/archive/clang-tidy-inventory-ledger.md) records C++20 findings and distinguishes compile commands for the same source file when their flags differ.

## PR repair workflow

The opt-in `fix-clang-tidy` skill targets an open pull request. It downloads the artifacts from all failed clang-tidy configurations in the relevant workflow run, groups findings that share a cause, and fixes the code. It commits and pushes the reviewed batch of fixes, then waits for the new CI results.

The skill can use targeted local replay when it is faster than another CI run. GitHub Actions provides the final clang-tidy result for the pushed revision and runs the full analysis matrix.

If the next run reports actionable findings, the skill diagnoses them before preparing another batch. A repeated finding calls for investigating the failed fix. A failure that prevents analysis calls for diagnosing the job and reporting any blocker that needs input. The check policy stays outside the repair loop.

## PR revisions and completion

- Analyze GitHub's prospective PR merge and record both the analyzed SHA and the PR head SHA. Use the head SHA to associate reports and subsequent runs with the intended branch revision.
- Treat invocation of the skill as authorization to push its own fix commits to the target PR branch. Watch the run for each pushed revision until clang-tidy passes or a concrete blocker requires input. Report unrelated check failures separately.
- Publish a single `clang-tidy` result that summarizes the four analysis jobs. Marking that result required for merging is a separate GitHub branch-rule decision.

## Glossary

**Analysis configuration** is the Clang toolchain, C++ standard, build type, and CMake options used to produce the compilation database for one CI run.

**Translation unit** is the source and included headers as seen by Clang for a compilation command. The same source can produce distinct translation units when compile flags or definitions differ.

**Diagnostic artifact** is a downloadable report from one failed CI analysis configuration. It carries findings, configuration, and translation-unit information to a local checkout.

**Local replay** runs clang-tidy with compile commands generated in the local checkout for selected configurations and translation units from a diagnostic artifact.
