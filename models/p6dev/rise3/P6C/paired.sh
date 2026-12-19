set -eu
R=$1
C=$2
for name in new old; do
 "$R" -Bu run.py "$name" blind --jobs 5 > "blind_$name.log"
 "$C" -Bu checks/audit.py "out/blind_$name" --jobs 5 > "blind_${name}_cad.log"
done
