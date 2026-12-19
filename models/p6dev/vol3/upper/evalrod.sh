#!/bin/bash
c=/tmp/microduck-cad-env/bin/python
for k in neck_front neck_rear;do
 if [[ $k = neck_front ]];then t="51 52 53";else t="62 64 68 72";fi
 "$c" -B contours.py $k $t >more$k.log 2>&1
 "$c" -B benchlinks.py $k $t >v2$k.log 2>&1
done
