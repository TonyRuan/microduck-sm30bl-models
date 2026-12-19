#!/bin/bash
set -e
c=/tmp/microduck-cad-env/bin/python
for i in 0 2 1; do
  k=($(echo head_carrier head_pitch_yaw head_yaw_roll));key=${k[$i]}
  for n in {1..270};do if grep -q "^$key 50 p" solve$i.log 2>/dev/null; then break;fi;sleep 2;done
  cat solve$i.log >>solve_links.log
  for n in {1..30};do [[ -s surface$key.log ]] && break;sleep 2;done
  sleep 8
  case $i in
   0) t='40 47 53 59';;
   1) t='45 54 60 67';;
   2) t='45 53 59 65';;
  esac
  "$c" -B benchlinks.py $key $t >verify$key.log 2>&1
done
