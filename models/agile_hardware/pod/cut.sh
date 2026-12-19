set -e
cd "$(dirname "$0")"
d=${1:-/tmp/microduck-slicer-cj4j/wasm}
for i in pod_bill pod_hood pod_face; do
 node cut.mjs "$d/package/dist" "$d/defs" skin $i grid25 > $i.json
done
