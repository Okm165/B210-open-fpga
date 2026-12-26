#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# The identity of host/ as a binary is built from it or usage.sh runs from it:
# the commit (git rev-parse HEAD), and when host/ differs from that commit,
# "-dirty-" and 12 hex digits of what git sees in host/ (every tracked or
# untracked, not ignored, file: its path and its content; staging changes
# nothing). One line; "unknown" outside a git work tree.
#
# host/b210/build.rs compiles it into every binary's --version;
# scripts/usage.sh compares that with the tree it runs from.
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT" || exit 1
commit=$(git rev-parse HEAD 2>/dev/null) || { echo unknown; exit 0; }
if [ -z "$(git status --porcelain -- host 2>/dev/null)" ]; then
    echo "$commit"
    exit 0
fi
files=$(git -c core.quotepath=off ls-files -co --exclude-standard -- host | sort -u | while IFS= read -r f; do
    [ -f "$f" ] && printf '%s\n' "$f"
done)
content=$({ printf '%s\n' "$files"; printf '%s\n' "$files" | git hash-object --stdin-paths; } | git hash-object --stdin)
echo "$commit-dirty-$(printf '%s' "$content" | cut -c1-12)"
