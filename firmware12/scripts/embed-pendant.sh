#!/bin/sh
set -eu
here="$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)"
dest="$here/main/pendant.html"
src="${1:-$here/../web12/dist/index.html}"
test -s "$src" || { printf 'Missing built pendant: %s\n' "$src" >&2; exit 1; }
cp "$src" "$dest.new"
mv "$dest.new" "$dest"
