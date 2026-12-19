set -eu
T="${WASM:-/tmp/microduck-slicer-cj4j/wasm}"
for k in "$@"; do
  node slice.mjs "$T/package/dist" "$T/defs" frame "$k" grid35 > "checks/$k.json"
  node -e "console.log('$k',require('./checks/$k.json').mass)"
done
