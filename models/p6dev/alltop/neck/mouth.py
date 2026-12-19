from sweep import *
from extract import export
j=read(ROOT/'compact_small/outputs/frame/placement.json')['joints']
def R(n,a):return tm.transformations.rotation_matrix(np.radians(a),j[n]['axis'],j[n]['center'])
def check():
 B=get(G/'simulation/seat.xml')
 base=solid(tm.load(path(k,'hardware')).apply_transform(np.array(read(D/'summary.json')[k]['print_to_assembly'])))
 for nm in ['mouth/F02_moving_fork','mouth/F03_drive_cheek','mouth/REF_SM30BL_horn','mouth/moving_hardware','mouth/moving_port_heads','mouth/moving_port_shanks']:
  f=solid(B[nm][1])
  for a in [0,4,8,11]:
   for b in [20,25,30]:
    x=f.transform((R('head_roll',a)@R('mouth',b))[:3]);y=x^base
    if y.volume()>0:print(nm,a,b,round(y.volume(),6),np.array(y.bounding_box()).round(3).tolist(),(y^guards(k)).volume(),flush=True)
if __name__=='__main__':check()
