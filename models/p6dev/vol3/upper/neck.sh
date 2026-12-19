#!/bin/bash
c=/tmp/microduck-cad-env/bin/python
for k in neck_front neck_rear;do
 "$c" -B contours.py $k 50 54 57 60 >emit$k.log 2>&1
 "$c" -B benchlinks.py $k 50 54 57 60 >verify$k.log 2>&1
done
