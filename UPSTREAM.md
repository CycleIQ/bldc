# Upstream VESC base

This repository is a fork of [vedderb/bldc](https://github.com/vedderb/bldc).
The cycleIQ firmware runs on top of an upstream **release branch**, not
upstream `master`.

| | |
| --- | --- |
| Current base | `release_7_00` at `7d0d5bdb` (VESC firmware 7.00) |
| Recorded in | [`scripts/upstream-base`](scripts/upstream-base) (the update script reads and updates it) |
| History | reset onto `release_7_00` in CycleIQ/bldc#18; the old history, including the 2024 fork of upstream `master`, is in the tags `archive/master-2026-12-14` and `v1.0.0` |

## The fork edits no upstream file

Everything cycleIQ-specific lives in paths upstream doesn't have:

| Path | What |
| --- | --- |
| `applications/cycleIQ/`, `applications/app_cycleiq.c` | the app |
| `hwconf/cycleIQ/` | the boards; `hw_<board>.h` also sets `APP_CUSTOM_TO_USE`, and `cycleiq_pins_<board>.{c,h}` is the app's pin capability table |
| `external/`, `.gitmodules` | the `cycleiq-protocol` submodule |
| `.github/` | workflows, and the fork README (`.github/README.md`, which GitHub shows instead of the upstream `README.md`) |
| `scripts/` | `update-upstream.sh`, `upstream-base`, `gen_compile_commands.py`, `flash.sh` |
| `AGENTS.md`, `CLAUDE.md`, `UPSTREAM.md`, `.ignore` | docs; `.ignore` keeps `lispBM/lispBM/test_reports/` (about 2.3M generated lines) out of searches |

The one exception is a line appended to `applications/applications.mk`:

```make
include applications/cycleIQ/cycleIQ.mk
```

Any other difference from the upstream base is a bug: the next update would
silently drop it. Keep it that way:

- Put new things in the paths above. If the app needs a hook in upstream code,
  first look for an existing one (board headers, `APP_CUSTOM_TO_USE`,
  `app_custom_*`, CAN and terminal callbacks); interrupt handlers for
  peripherals upstream doesn't use (such as `TIM6`/`TIM7`) live in the app.
- If an upstream edit is truly unavoidable, it needs Dawid's approval, and
  `scripts/update-upstream.sh` must learn to reapply it, as it does for the
  `applications.mk` line.
- Don't reformat upstream files or delete upstream boards.

Check with (`git fetch --unshallow` first in a shallow clone):

```sh
scripts/update-upstream.sh --check
```

## Board defaults

`hwconf/cycleIQ/<board>/mcconf_<board>.h` and `appconf_<board>.h` are VESC Tool
exports. `hw_<board>.h` includes them at its end, so the hw defines win, and
each has its own include guard, so upstream's `motor/mcconf_default.h` and
`applications/appconf_default.h` still fill in any field the export predates.
Don't copy them over the upstream defaults.

## Disabled upstream features

Both cycleIQ boards build without **LispBM** and **Black Magic** to leave room
in flash for the cycleIQ app; neither feature is used by the app or boards.
Neither needs an edit to an upstream file:

- **LispBM** is turned off for cycleIQ targets by `USE_LISPBM := 0` in
  `applications/cycleIQ/cycleIQ.mk`, which `make/fw.mk` includes before
  checking `USE_LISPBM`. To turn it back on for one build, pass `USE_LISPBM=1`
  to `make` (e.g. `make cycleiq_mini USE_LISPBM=1`); to re-enable it by default,
  remove that block. Without LispBM, upstream `comm/commands.c` emits three
  warnings about `lispif_print_prefix` in the unused `commands_printf_lisp()`,
  which the linker drops.
- **Black Magic** is turned off by `#define HAS_BLACKMAGIC 0` in each board's
  `hwconf/cycleIQ/<board>/hw_<board>.h` (`conf_general.h` defaults it to `1`
  only when the board header leaves it undefined). To turn it back on, remove
  that define or set it to `1` in the board header.

## Updating to a newer upstream release

Since the fork only adds its own paths, an update needs no conflict resolution:
the result is upstream's new tree plus the fork's paths. Upstream's release
branches and `master` diverge (fixes are cherry-picked between them), so a plain
`git merge` reports conflicts in files the fork never touched; the script
avoids that by taking upstream's version of every upstream file.

1. Open an issue (label `safety`: motor control changes underneath the app).
2. On a branch from `master`:

   ```sh
   scripts/update-upstream.sh release_X_YY
   ```

   It refuses to run if `HEAD` edits an upstream file, records upstream
   `release_X_YY` as the merge's second parent, builds the tree, updates
   `scripts/upstream-base`, and leaves the merge uncommitted.
3. Build every cycleIQ target with no warnings, run
   `make -C applications/cycleIQ/tests run`, and compare the
   `MCCONF_*`/`APPCONF_*` values before and after (see the PR for
   CycleIQ/bldc#9 for the method). Only new fields may appear. Check the app's
   use of upstream APIs (`mc_interface_*`, `comm_can_*`, `conf_general_*`,
   the EEPROM and terminal calls) against upstream's changes.
4. Update the table at the top of this file, then commit.
5. The PR **must land as a merge commit**, not a squash, or the upstream parent
   is lost from the history. The repository is
   squash-only, so Dawid allows merge commits in the `Main` ruleset for that
   one PR.
6. Ride test before tagging a release.

Never merge upstream `master` (unreleased); the script only accepts
`release_*` branches.
