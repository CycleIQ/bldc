#!/usr/bin/env bash
# Formats the cycleIQ code, and only the cycleIQ code: every tracked .c/.h
# under applications/cycleIQ/, applications/app_cycleiq.c and the boards' pin
# tables (hwconf/cycleIQ/*/cycleiq_pins_*). Upstream VESC
# files are never touched, so upstream merges stay clean.
#
#   applications/cycleIQ/format.sh           reformat in place
#   applications/cycleIQ/format.sh --check   fail if anything is unformatted
#
# Use clang-format 21.1.8 (`pip install clang-format==21.1.8`), the version CI
# pins; other versions can format differently.
set -euo pipefail

root="$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
cd "$root"

style="file:applications/cycleIQ/.clang-format"
mapfile -t files < <(git ls-files -- \
  'applications/cycleIQ/*.c' 'applications/cycleIQ/*.h' \
  'applications/app_cycleiq.c' \
  'hwconf/cycleIQ/*/cycleiq_pins_*.c' 'hwconf/cycleIQ/*/cycleiq_pins_*.h')

if [ "${#files[@]}" -eq 0 ]; then
  echo "format.sh: no cycleIQ sources found" >&2
  exit 1
fi

clang_format="${CLANG_FORMAT:-clang-format}"
"$clang_format" --version

case "${1:-}" in
--check)
  "$clang_format" --style="$style" --dry-run --Werror "${files[@]}"
  echo "format.sh: ${#files[@]} cycleIQ files are formatted"
  ;;
"")
  "$clang_format" --style="$style" -i "${files[@]}"
  ;;
*)
  echo "usage: $0 [--check]" >&2
  exit 2
  ;;
esac
