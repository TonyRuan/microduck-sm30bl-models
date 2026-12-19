from scan import *
for f in sys.argv[1:]or ['phase5.jsonl']:
 for x in [json.loads(i)for i in open(f)]:
  print(x['p'],*[round(x[k],3)for k in 'sec dx dy sat ank ap aa rms slip slip1k fslip pen fmax f99 alternations lift'.split()])
