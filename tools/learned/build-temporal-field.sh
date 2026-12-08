#!/usr/bin/env bash
# Regenerate the embedded SIMD module with Zig 0.14.1. No toolchain is needed at runtime.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
temp=$(mktemp -d)
trap 'rm -rf "$temp"' EXIT
zig cc -target wasm32-freestanding -O3 -msimd128 -ffp-contract=off -nostdlib \
  -Wl,--no-entry -Wl,--export=input_ptr -Wl,--export=kernel_ptr -Wl,--export=bias_ptr \
  -Wl,--export=output_ptr -Wl,--export=field_conv -Wl,--export-memory -Wl,--strip-all \
  "$root/tools/learned/temporal-field.c" -o "$temp/kernel.wasm"
node --input-type=module - "$temp/kernel.wasm" "$root/drf/upper-trained/general/temporal-wall/spatial/field-kernel.mjs" <<'JS'
import fs from 'node:fs';
fs.writeFileSync(process.argv[3], 'export default "' + fs.readFileSync(process.argv[2]).toString('base64') + '";\n');
JS
