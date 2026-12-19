from range import *
check=Check()
choices=[(6,0),(6,2),(8,0),(8,2)]
r=check.run(choices,groups(.25),4.0)
(D/'final_gap.json').write_text(json.dumps(r,indent=1))
for t in r['scans']:
 print(t['d_mm'],t['ax_mm'],sorted(t['clearances'].items(),key=lambda v:v[1][0])[:5])
