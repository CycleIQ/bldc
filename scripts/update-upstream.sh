#!/usr/bin/env bash
# Merge an upstream VESC release into the cycleIQ fork, or check that the fork
# edits no upstream file. See UPSTREAM.md.
#
#   scripts/update-upstream.sh release_X_YY     merge upstream release_X_YY
#   scripts/update-upstream.sh --check [<ref>]  list fork edits to upstream files
#
# scripts/upstream-base holds the upstream branch and commit the fork is on;
# --check compares with it by default, and a merge updates it.
#
# The fork only adds its own paths (FORK_PATHS) plus one line appended to
# applications/applications.mk (APPS_MK_LINE). So a merge needs no conflict
# resolution: the result is upstream's tree, plus the fork paths from HEAD,
# plus that one line. The merge is recorded with upstream as the second parent
# and left uncommitted for review.
set -euo pipefail

UPSTREAM_URL=https://github.com/vedderb/bldc.git

# Paths the fork owns. Upstream has nothing here; anything outside them is
# upstream's and is taken from upstream as is.
FORK_PATHS=(
	.github
	.gitmodules
	.ignore
	AGENTS.md
	CLAUDE.md
	UPSTREAM.md
	applications/app_cycleiq.c
	applications/cycleIQ
	external
	hwconf/cycleIQ
	scripts
)

BASE_FILE=scripts/upstream-base
APPS_MK=applications/applications.mk
APPS_MK_LINE='include applications/cycleIQ/cycleIQ.mk'

die() {
	echo "error: $*" >&2
	exit 1
}

pathspec_excluding_fork() {
	local p
	printf '%s\n' .
	for p in "${FORK_PATHS[@]}"; do
		printf ':(exclude)%s\n' "$p"
	done
}

# Prints every upstream file that differs between <ref> and the working tree,
# except the one allowed line in applications.mk. Returns 1 if there is any.
check() {
	local ref=$1 bad=0 extra
	mapfile -t spec < <(pathspec_excluding_fork)
	while IFS= read -r file; do
		if [[ $file == "$APPS_MK" ]]; then
			extra=$(git diff "$ref" -- "$APPS_MK" | grep '^[-+][^-+]' |
				grep -vxF "+$APPS_MK_LINE" | grep -vx '+' || true)
			[[ -z $extra ]] && continue
		fi
		echo "$file"
		bad=1
	done < <(git diff --name-only "$ref" -- "${spec[@]}")
	return $bad
}

cd "$(git rev-parse --show-toplevel)"
read -r base_branch base_commit < "$BASE_FILE" || die "can't read $BASE_FILE"
git cat-file -e "$base_commit^{commit}" 2> /dev/null ||
	die "upstream base $base_commit is missing; run 'git fetch --unshallow' or fetch $base_branch"

if [[ ${1:-} == --check ]]; then
	[[ $# -le 2 ]] || die "usage: $0 --check [<upstream ref>]"
	ref=${2:-$base_commit}
	if check "$ref"; then
		echo "ok: no fork edits to upstream files ($ref) besides '$APPS_MK_LINE'"
	else
		echo "error: the files above differ from $ref outside the fork's paths" >&2
		exit 1
	fi
	exit 0
fi

[[ $# -eq 1 && $1 != -* ]] || die "usage: $0 release_X_YY | --check <ref>"
branch=$1
[[ $branch == release_* ]] || die "merge an upstream release_* branch, never upstream master"

[[ -z $(git status --porcelain --untracked-files=no) ]] || die "commit or stash your changes first"
[[ ! -e "$(git rev-parse --git-path MERGE_HEAD)" ]] || die "a merge is already in progress"

if ! git remote get-url upstream > /dev/null 2>&1; then
	git remote add upstream "$UPSTREAM_URL"
fi
git fetch upstream "$branch"
target=$(git rev-parse FETCH_HEAD)

if ! check "$base_commit"; then
	die "HEAD edits the upstream files above (base $base_branch $base_commit); move those edits into the fork's paths first, or the merge would drop them"
fi

if git merge-base --is-ancestor "$target" HEAD; then
	echo "already up to date with upstream $branch ($target)"
	exit 0
fi

# Record upstream as a parent without touching the tree, then build the tree.
git merge --no-ff --no-commit -s ours -m "chore: merge upstream VESC $branch" "$target"
git read-tree --reset -u "$target"
git checkout HEAD -- "${FORK_PATHS[@]}"
if ! grep -qxF "$APPS_MK_LINE" "$APPS_MK"; then
	printf '\n%s\n' "$APPS_MK_LINE" >> "$APPS_MK"
	git add "$APPS_MK"
fi
echo "$branch $target" > "$BASE_FILE"
git add "$BASE_FILE"

if ! check "$target"; then
	die "the merge left upstream files changed (above); abort with 'git merge --abort'"
fi

cat << EOF

Merged upstream $branch ($target), not committed yet.
Upstream changes: git diff --cached --stat HEAD
Next (UPSTREAM.md): build every cycleIQ target, run the host tests, compare
the MCCONF_*/APPCONF_* defaults, update UPSTREAM.md, then 'git commit'.
EOF
