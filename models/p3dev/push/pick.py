from gate import *
def one(info):
 k,c,l=info
 params=[{},dict(dt=.0005),dict(ratio=.9,rpm=65.7),dict(mu=.55)][c]
 e=Probe(xml,bounds=xml.parent/'bounds.json',**params)
 z=e.run(*cmd(k),linear=l)
 a=z['primary'][0]
 return [k,c,int(l),z['stable'],*(round(float(f),3)for f in [a['rise_mm'],a['clearance_mm'],a['flight_ms'],z['max_tilt_deg'],z['end_tilt_deg'],z['peak_rad_s'],z['sat_ms'],z['drift_mm'],z['limit_margin_deg']])]
if __name__=='__main__':
 import sys
 with mp.Pool(int(sys.argv[1]))as p:
  for f in p.imap(one,[(k,c,l)for k in sys.argv[2:]for c in range(4)for l in [False,True]]):print(*f,flush=True)
