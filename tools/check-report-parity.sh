#!/bin/sh
set -eu

cd "$(dirname "$0")/.."
for prerequisite in wasmtime shasum; do
    if ! command -v "$prerequisite" >/dev/null; then
        echo "Report parity requires $prerequisite on PATH" >&2
        exit 1
    fi
done

native_target=$(rustc -vV | sed -n 's/^host: //p')
test -n "$native_target"
check_dir=$(mktemp -d)
trap 'rm -rf "$check_dir"' EXIT
trap 'exit 1' HUP INT TERM
native="$check_dir/native"
wasm="$check_dir/wasm"

for units in metres millimetres; do
    cargo run --locked --quiet --release -p assur-check --example report-parity \
        --target "$native_target" -- "$units" > "$native"
    CARGO_TARGET_WASM32_WASIP1_RUNNER='wasmtime run' \
        cargo run --locked --quiet --release -p assur-check --example report-parity \
        --target wasm32-wasip1 -- "$units" > "$wasm"
    test -s "$native"
    test -s "$wasm"
    native_checksum=$(shasum -a 256 < "$native")
    wasm_checksum=$(shasum -a 256 < "$wasm")
    native_digest=${native_checksum%% *}
    wasm_digest=${wasm_checksum%% *}
    if test "$native_digest" != "$wasm_digest"; then
        echo "Report parity failed ($units): native $native_digest, Wasm $wasm_digest" >&2
        diff -u "$native" "$wasm" >&2 || true
        exit 1
    fi
    echo "Native/Wasm report digest ($units): $native_digest"
done
