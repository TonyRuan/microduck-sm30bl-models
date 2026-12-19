from jump.replay import *
xml=Path('../MicroDuck_SM30BL_P3/simulation/balance.xml').resolve()
old=mj.MjModel.from_xml_path('../../p2study/MicroDuck_P2/simulation/balance.xml')
def cmd(k):
 d=np.load(k+'.npz')
 return d['act']-old.key_ctrl[0],int(d['rate'])
if __name__=='__main__':
 import sys
 e=Probe(xml,bounds=xml.parent/'bounds.json')
 for k in sys.argv[1:]:
  for l in [False,True]:
   z=e.run(*cmd(k),linear=l)
   print(k,l,z['primary'],z['stable'],[round(float(z[f]),3)for f in ['max_tilt_deg','end_tilt_deg','peak_rad_s','sat_ms','other_contacts','limit_margin_deg']],flush=True)
