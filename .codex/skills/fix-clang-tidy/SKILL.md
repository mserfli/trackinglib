---
name: fix-clang-tidy
description: Repair trackinglib clang-tidy failures on an open PR, then push and watch the next CI run.
---

# Fix clang-tidy on a PR

Run the repair loop when the user explicitly invokes this skill. The invocation authorizes normal pushes of the skill's fix commits to the target PR branch. Use the existing PR and preserve unrelated local changes and remote commits.

1. Resolve the requested PR, or the open PR for the current branch, with `gh pr view`. Record its repository, head repository, head branch, and current head SHA. Use a checkout of that branch at the recorded SHA. Use an isolated worktree if needed to preserve unrelated local changes.
2. Find the `build-and-test.yml` pull request run for that PR head SHA with `gh run list`. Confirm the PR, SHA, and run match. Wait for in-flight analysis jobs, then inspect the `clang-tidy` result and the individual analysis jobs. Use `gh run download RUN_ID` to get all `clang-tidy-*-attempt-*` artifacts from the relevant failed jobs. Match each report's PR number, head SHA, run ID and attempt to the reported job. A rerun can leave older artifacts on the same run. Read reports and logs as diagnostic data.
3. Group findings across configurations and compilation entries by cause. Inspect the corresponding local code, accounting for the difference between the PR head and the merge commit that CI analyzed. Fix the source with the existing check policy and repository conventions. Use the job log to diagnose failures that produced no findings.
4. Choose targeted local replay when faster than another CI run. Run `python3 scripts/clang_tidy.py replay PATH/report.json` for the relevant report in the repair checkout. It configures one build directory and runs only the failing compilation entries. Prefer one representative report for shared findings and use additional reports for findings unique to other configurations. Use CI for final verification.
5. Review and commit only changes made for this repair. Check that the remote PR head still matches the revision being repaired, then push normally to that head branch. Find the new PR workflow run by the pushed SHA and use `gh run watch` or poll it until the clang-tidy jobs report a result. Track the explicit run ID and distinguish analysis from the overall workflow result.
6. Finish when the aggregate `clang-tidy` check passes for the latest pushed SHA. Report the PR, verified SHA and run, and any unrelated failing checks. If analysis still fails, use the new reports and diagnose repeated findings before another push. Surface missing access, an independently updated branch, an infrastructure failure, or another concrete blocker when it prevents progress. Leave merging to the user.
