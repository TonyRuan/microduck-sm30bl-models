set -e
cd "$(dirname "$0")"
c=/tmp/microduck-cad-env/bin/python
$c -B make.py 4 0
$c -B open.py
$c -B check.py 4 0
$c -B slice.py 4 0
$c -B stiff.py 1.4 d4_x0
$c -B stiff.py 1.8 d4_x0
$c -B review.py d4_x0
$c -B finalpath.py
$c -B lateral.py
