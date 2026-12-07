#!/usr/bin/env bash
# Prints the git tree of the working folder as it is now, uncommitted and
# untracked files included. Doesn't touch the index or the branch.

set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

dir="$(mktemp -d)"
trap 'rm -rf "$dir"' EXIT
cp "$(git rev-parse --git-path index)" "$dir/index"
export GIT_INDEX_FILE="$dir/index"
git add -A 2>/dev/null
git write-tree
