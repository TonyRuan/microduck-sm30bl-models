set -eu
c=/tmp/microduck-cad-env/bin/python
r=/tmp/microduck-rl-env/bin/python
$c -B contact.py; $r -B finalize.py; $r -B checkproxy.py
cd P6I_Sim
$c -B seat_cert.py >certify.log 2>&1 & p=$!
$r -B run.py new nominal --jobs 4 >nominal.log 2>&1
wait $p
tail -9 nominal.log
