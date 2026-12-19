from build import *
sys.path.insert(0,str(O))
from loadtest import bodyload
def update(h,a,off):
 v=top.load('full_lite_plain0')[31];v.update(h=h,a=a,off=off)
 export(path(None),v,'ready')
 z=bodyload('ready',off)
 return z
if __name__=='__main__':
 if len(sys.argv)>1:
  z=update(*map(float,sys.argv[1:]))
  load=json.loads((M/'loadcases.json').read_text());load['ready']=z;save(M/'loadcases.json',load)
 else:
  rows={}
  for h,a,b in [(-27.9,.7,9.7),(-25,2,9.7),(-23,2,9.7),(-21,2,9.7),(-20,1,9.7),(-19,0,9.7),(-18,2,9.7),(-16,0,9.7),(-18,3,9.7),(-16,3,9.7),(-16,6,9.7),(-14,6,9.7)]:
   z=update(h,a,b);rows[str((h,a,b))]=z
   print('CASE',h,a,b,*np.round([z['extra_z_mm'],z['stand']['max_Nm'],z['nod2.5']['min_edge_mm'],z['dip_15']['max_Nm'],z['dip_15']['peak_speed'],z['dip_20']['max_Nm'],z['dip_20']['peak_speed']],3),flush=True)
  save(D/'stance_temp.json',rows)
