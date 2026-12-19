from range import *
check=Check()
choices=[(0,0)]+list(itertools.product((8,10,12),(-6,-4,-2,0,2,4)))
r=check.run(choices,groups(.25),1.6)
(D/'gap.json').write_text(json.dumps(r,indent=1))
for t in r['scans']:
 print(t['d_mm'],t['ax_mm'],sorted(t['clearances'].items(),key=lambda v:v[1][0])[:1])
