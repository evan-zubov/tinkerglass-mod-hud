# Pre-commit astra-review policy

This file is loaded through `opencode.jsonc` (`instructions`). It applies to **every**
`git commit` in this repository, including `git commit --amend`, merges, cherry-picks,
reverts, and rebases that create commits. `AGENTS.md` is not modified by this policy.

`opencode.jsonc` turns these commit-creating shell commands into permission prompts,
and the local plugin `.opencode/plugins/review-policy/index.ts` puts the exact question
below into that pre-execution prompt. The agent must still ask the user with the
question tool before attempting the command and must honor the answer before running
any commit-creating command.

## Marker

`checked` is a local, moving Git tag that marks the last commit covered by
`astra-review`. Never move, delete, or reuse a version tag (`vX.Y.Z`); only the
`checked` marker is mutable.

Check whether it exists with:

```sh
git rev-parse -q --verify refs/tags/checked
```

## Before any git commit

1. **Stop before running `git commit`** (including `--amend`, merge, cherry-pick,
   revert, or rebase that creates a commit) and ask the user using the question tool,
   exactly:

   `Выполнть astra-review?`

   Do not start the commit until the user has answered.

2. **If the user refuses or declines:**
   - Do not run `astra-review`.
   - Do not create, move, or delete the `checked` tag.
   - Continue with the requested commit (subject to the repository's normal checks).

3. **If the user agrees:**
   - Determine the review range:
     - If the `checked` tag exists: every commit after it (`checked..HEAD`) **plus**
       all pending changes that are about to be committed.
     - If the `checked` tag does not exist yet: every commit reachable from `HEAD`
       (the whole current branch history), **including the root commit itself reviewed
       against Git's empty tree**, **plus** all pending changes that are about to be
       committed.
   - Collect the complete pending diff for review, including all three parts:
     - staged changes: `git diff --cached`;
     - unstaged changes to tracked files: `git diff`;
     - untracked files intended for the commit: list them with
       `git ls-files --others --exclude-standard` and read/inspect their full contents
       (for example with the read tool or `git diff --no-index -- /dev/null <file>`).
   - Invoke the `astra-review` subagent to review the exact commit range and **all**
     pending changes (staged, unstaged, and intended untracked files). Pass the base:
     - `checked` when the tag exists;
     - Git's empty tree (`4b825dc642cb6eb9a060e54bf8d69288fbee4904`, or
       `git hash-object -t tree /dev/null`) when `checked` does not exist, so the root
       commit is included.
     Pass `HEAD` and the complete pending diff scope too. Wait for the review result.
   - Address every actionable review finding: fix code, tests, and documentation as
     needed, rerun the required checks, and verify the resulting diff. If a finding
     cannot be resolved safely, report it to the user before committing.
   - Create the requested commit only after the review fixes and checks pass.
   - After a successful reviewed commit, move the marker to the new last checked
     commit:

     ```sh
     git tag -f checked HEAD
     ```

   - If the review is not completed, or the commit is aborted or fails, leave
     `checked` untouched.

4. Ask the same question again before **every** subsequent commit, even if the
   previous changes were reviewed, the commit is small, or the user previously
   answered.

## Useful git commands

- Commits after the marker: `git log --oneline checked..HEAD`
- Pending state: `git status --short`
- Staged diff: `git diff --cached`
- Unstaged tracked diff: `git diff`
- Untracked files: `git ls-files --others --exclude-standard`
- Root commit review base when `checked` is absent: `git hash-object -t tree /dev/null`
  (the well-known empty tree is `4b825dc642cb6eb9a060e54bf8d69288fbee4904`)
- Review base when the marker exists: `git rev-parse checked`
- Move the marker after a reviewed commit: `git tag -f checked HEAD`
