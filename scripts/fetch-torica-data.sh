#!/bin/sh
# Fetches TORICA's published analysis repositories into a local cache
# OUTSIDE this repository tree. TORICA's data is never copied into the
# analyzer repository (see README "Data policy").
#
# Usage:
#   scripts/fetch-torica-data.sh [cache-dir]
# The cache dir defaults to $TORICA_DATA_DIR, then to ~/workspace/torica-logs.
# Point the analyzer at the same directory with --data-dir or TORICA_DATA_DIR.
set -eu

CACHE_DIR="${1:-${TORICA_DATA_DIR:-$HOME/workspace/torica-logs}}"
mkdir -p "$CACHE_DIR"

for repo in 25th_Analysis; do
    if [ -d "$CACHE_DIR/$repo/.git" ]; then
        echo "updating $repo in $CACHE_DIR"
        git -C "$CACHE_DIR/$repo" pull --ff-only
    else
        echo "cloning $repo into $CACHE_DIR"
        git clone "https://github.com/torica-org/$repo" "$CACHE_DIR/$repo"
    fi
done

echo "measured log: $CACHE_DIR/25th_Analysis/getWindVector/src/2025FlightLog.csv"
