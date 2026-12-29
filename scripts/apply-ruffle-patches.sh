#!/bin/sh
set -eu

repo_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
ruffle_dir=${1:-"$repo_dir/ruffle"}
patch_file="$repo_dir/scripts/ruffle-pointer-refresh.patch"

if ! git -C "$ruffle_dir" apply --reverse --check "$patch_file" 2>/dev/null; then
    git -C "$ruffle_dir" apply "$patch_file"
fi
