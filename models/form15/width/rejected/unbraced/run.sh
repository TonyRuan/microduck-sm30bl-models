set -e
cd "$(dirname "$0")"
c=/tmp/microduck-cad-env/bin/python
$c -B make.py "$@"
$c -B check.py "$@"
$c -B slice.py "$@"
