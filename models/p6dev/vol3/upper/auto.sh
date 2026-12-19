#!/bin/bash
set -eu
c=/tmp/microduck-cad-env/bin/python
for k in "$@"; do
 for j in {1..300};do if grep -q "^$k 50 p" solve_links.log headL.log headR.log;then break;fi;sleep 2;done
 sleep 1
 case $k in 
 neck*) t="14 23 32 42 52";;
 head_carrier) t="40 47 53 59";;
 head_pitch_yaw) t="45 54 60 67";;
 head_yaw_roll) t="45 53 59 65";;
 *) t="24 33 44 53";;
 esac
 "$c" -B contours.py "$k" $t >"surface$k.log" 2>&1
done
