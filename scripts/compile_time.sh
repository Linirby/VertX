#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

if [ -f "$REPO_ROOT/build/.ninja_log" ]; then
    echo "Files compile time:"
    awk -F'\t' 'NR>1 { t[$4]=($2-$1)/1000 } END { for (f in t) printf "%6.2fs  %s\n", t[f], f }' build/.ninja_log | sort -rn
else
    echo "Not build/.ninja_log found"
fi
