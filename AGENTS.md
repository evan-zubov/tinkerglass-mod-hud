# HUD development

## Version tracking and rollback

- Every version, including every experimental build installed on goggles, must have a dedicated Git commit and an annotated tag named `v<version>` matching `mod.json`. Use a new version for each changed build. Never move or reuse a tag.
- Before a new experiment, verify that the current baseline has a tag. Keep unrelated work out of the version commit. Record the change, test results and previous known-good tag (if known) in the commit or tag message.
- Run `node test/run.mjs ../tinkerglass` and the target build. Review the diff, commit the version, then run `git tag -a vX.Y.Z -m "HUD X.Y.Z — change and test status"`. Verify that the tag resolves to HEAD, its manifest matches, and the build inputs are clean before installing. Record the tag and commit with flight results.
- Roll back by rebuilding the known-good tag in a separate worktree. Preserve failed experiments and their tags. Never reset a dirty checkout or overwrite local edits. Publish commits and tags only when authorized.

## Device experiments

- Start with offline analysis. Never run raw ION cache synchronization probes on the goggles. Earlier probes caused kernel panics. Keep unverified C2D and DMA calls out of the live DJI process.
- Confirm the aircraft is grounded and motors are off before any experiment that may interrupt FPV. Do not commit proprietary firmware, dumps, logs or device identifiers.

## Outstanding work

- Keep TODO.md in English. Update it in the same change as the work it tracks. Remove completed items and empty sections. For partially completed items, retain only the remaining work, including pending verification. Record completed work and test results in Git, outside TODO.md.
