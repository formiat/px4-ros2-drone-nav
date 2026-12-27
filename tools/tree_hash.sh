#!/usr/bin/env bash
# tree_hash.sh: the git tree hash of the working tree as it stands, the tracked files with their changes and the
# untracked ones that are not ignored: what a gate judged (tools/gates.sh writes it beside its flag) and what a
# release stands on (tools/release_check.sh compares the two). The tree's hash and not a commit's: a gate runs
# before the commit it permits; on a clean tree it is HEAD^{tree}. Nothing of the checkout changes: the index is a
# temporary one.
set -eu
cd "$(dirname "${BASH_SOURCE[0]}")/.."
index=$(mktemp)
trap 'rm -f "$index"' EXIT
export GIT_INDEX_FILE=$index
git read-tree HEAD
git add --all .
git write-tree
