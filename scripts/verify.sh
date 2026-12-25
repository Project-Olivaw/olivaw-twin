#!/bin/sh
# Everything that must be green. Independent parts run at the same time, with few processes.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
(for c in wire imu sitl; do (cd $c && cargo fmt --check && cargo test -q && cargo clippy -q --all-targets -- -D warnings) || exit 1; done) >"$tmp/wire" 2>&1 & w=$!
(cd core && uv run ruff check . && uv run pyright && uv run twin sync --check && uv run pytest -n 4) >"$tmp/core" 2>&1 & c=$!
if [ -d viewer/node_modules ]; then (cd viewer && pnpm verify) >"$tmp/viewer" 2>&1 & v=$!; else v=; echo "viewer: skipped, run pnpm install in viewer/"; fi
bad=0
wait $w && echo "wire, imu: ok" || { bad=1; cat "$tmp/wire"; }
wait $c && echo "core: ok" || { bad=1; cat "$tmp/core"; }
[ -z "$v" ] || { wait $v && echo "viewer: ok" || { bad=1; cat "$tmp/viewer"; }; }
exit $bad
