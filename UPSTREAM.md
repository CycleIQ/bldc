# Upstream VESC base

This repository is a fork of [vedderb/bldc](https://github.com/vedderb/bldc).
The cycleIQ firmware runs on top of an upstream **release branch**, not
upstream `master`.

| | |
| --- | --- |
| Current base | `release_7_00` at `7d0d5bdb` (VESC firmware 7.00) |
| Previous base | `release_6_05` (6.05), until CycleIQ/bldc#9 |

## Fork changes to upstream files

Everything cycleIQ-specific lives in `applications/cycleIQ/`,
`applications/app_cycleiq.c`, `hwconf/cycleIQ/` and `external/`. The only
edits to upstream files are:

| File | Change |
| --- | --- |
| `conf_general.h` | `APP_CUSTOM_TO_USE` is `"app_cycleiq.c"` |
| `applications/applications.mk` | includes `applications/cycleIQ/cycleIQ.mk` |
| `irq_handlers.c` | `EXTI15_10_IRQHandler` for the PAS inputs (EXTI lines 10 and 11) |
| `Makefile` | `make lsp` target (`scripts/gen_compile_commands.py`) |
| `README.md`, `.gitignore`, `.clangd` | fork notes and editor setup |
| `.travis.yml`, `applications/app_custom_template.c` | deleted |
| `lispBM/lispBM/test_reports/` | deleted: generated LispBM coverage reports (about 2.3M lines, not used by the build). Upstream only ever adds new `version_*` folders there; delete them again after an update |

Keep this table current. Any other difference from the upstream base is a bug.
Check with:

```sh
git remote add upstream https://github.com/vedderb/bldc.git   # once
git fetch upstream release_7_00
git diff --stat upstream/release_7_00 HEAD -- . \
  ':!applications/cycleIQ' ':!applications/app_cycleiq.c' \
  ':!hwconf/cycleIQ' ':!external' ':!.github' ':!scripts' \
  ':!AGENTS.md' ':!CLAUDE.md' ':!UPSTREAM.md' ':!.gitmodules' \
  ':!lispBM/lispBM/test_reports'
```

## Board defaults

`hwconf/cycleIQ/<board>/mcconf_<board>.h` and `appconf_<board>.h` are VESC Tool
exports. `hw_<board>.h` includes them at its end, so the hw defines win, and
each has its own include guard, so upstream's `motor/mcconf_default.h` and
`applications/appconf_default.h` still fill in any field the export predates.
Don't copy them over the upstream defaults.

## Updating to a newer upstream release

`master`'s merge base with upstream is the `release_7_00` commit above, so the
next update is an ordinary merge:

1. Open an issue (label `safety`: motor control changes underneath the app).
2. `git fetch upstream release_X_YY` and `git merge upstream/release_X_YY` on a
   branch from `master`. Resolve conflicts keeping only the fork changes above.
3. Build every cycleIQ target with no warnings, run
   `make -C applications/cycleIQ/tests run`, and compare the
   `MCCONF_*`/`APPCONF_*` values before and after (see the PR for
   CycleIQ/bldc#9 for the method). Only new fields may appear.
4. Update the table at the top of this file and `WORKING.md`.
5. The PR **must land as a merge commit**, not a squash, or the upstream parent
   is lost and the next update can't merge cleanly. The repository is
   squash-only, so Dawid allows merge commits in the `Main` ruleset for that
   one PR.
6. Ride test before tagging a release.

Don't reformat upstream files, and don't delete upstream boards: both turn every
future update into conflicts.
