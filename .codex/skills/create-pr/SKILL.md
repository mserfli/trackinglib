---
name: create-pr
description: Open or find a GitHub pull request for trackinglib's current branch, using the repository's title convention and leaving validation to CI. Use when asked to create a PR or when invoked as $create-pr.
---

Use the current branch as the PR head and the GitHub repository's default branch as the base unless the user names another base. Determine the repository and default branch with Git and `gh repo view`. If HEAD is detached or the head and base are the same branch, report the blocker.

Look for an open PR for the current head in the target repository. If one exists, return its URL. Otherwise, review the committed changes against the base to write the title and summarize what changed and why. Use Git history and diff inspection for drafting. Leave build, test, lint, formatting, and standalone-header checks to CI unless the user requests local validation.

Use this title format:

`<category>(<subject or topic>): <short description> [#<issue-number>]`

Choose exactly one category from this list based on the primary purpose of the PR.

| Category | Use when the PR primarily |
| --- | --- |
| `feature` | Adds a capability or extends supported behavior. |
| `fix` | Corrects a defect or restores intended behavior. |
| `docs` | Updates documentation or examples for readers. |
| `refactor` | Changes code structure while preserving behavior. |
| `test` | Adds or changes tests or test infrastructure. |
| `build` | Changes build configuration, dependencies, or packaging. |
| `ci` | Changes automated CI workflows or jobs. |
| `chore` | Handles repository maintenance outside the other categories. |

For a mixed PR, use the category that describes why the change is being made. Supporting tests, documentation, and cleanup follow that primary category.

- Use a short lowercase topic, with hyphens between words when needed. Write the description in the imperative and omit the final period.
- Include the bracketed issue suffix only when a related GitHub issue is explicitly identified by the user or clearly referenced in the branch or commits. Use `[#123]` for an issue in the target repository and `[owner/repo#123]` for an issue in another repository. If several issues are linked, use the primary issue in the title when identifiable and list the related issues in the body.

Examples:

- `feature(motion-models): add constant-turn tracking`
- `fix(include-guards): generate valid UUID macros [#123]`
- `chore(devcontainer): simplify Codex setup`

Publish the branch with a normal push if the remote head needs updating. Use the existing upstream where appropriate and retain local working-tree changes and commit history. If a normal push fails, diagnose and report any blocker that requires a change to the user's history or work.

Create the PR with `gh pr create` using explicit base, head, and title arguments. Write the body to a temporary file and pass it with `--body-file`. Include a concise summary and relevant issue links. Report the PR URL and any blocker if creation could not complete.
