from mouth import *
def cutter():
 h=.33;lo=np.array([42.,7.,329.]);hi=np.array([77.,37.,362.])
 ed=[np.arange(a,b,h)for a,b in zip(lo,hi)]
 B=get(G/'simulation/seat.xml')
 data=np.zeros([len(a)-1 for a in ed],bool)
 for nm in ['mouth/F02_moving_fork','mouth/F03_drive_cheek']:
  f=B[nm][1]
  for angle in [-2,0,2,4,6,8,10,11]:
   for opening in [12,15,18,21,24,27,30]:
    t=R('head_roll',angle)@R('mouth',opening)
    data|=grid(f.copy().apply_transform(t),ed)
  print(nm,data.sum(),flush=True)
 data[[0,-1]]=False;data[:,[0,-1]]=False;data[:,:,[0,-1]]=False
 delta=gaussian_filter((edt(~data)-edt(data))*h,1.15)
 np.savez_compressed(D/'arc.npz',delta=delta,h=h,lo=lo)
def build(radius=.84):
 arr=np.load(D/'arc.npz');h=float(arr['h']);lo=arr['lo']
 val=radius-arr['delta']
 val[[0,-1]]=-.6;val[:,[0,-1]]=-.6;val[:,:,[0,-1]]=-.6
 tool=isosurface(val,lo+h*.5,h,.058)
 T=np.array(read(D/'summary.json')[k]['print_to_assembly'])
 base=solid(tm.load(path(k,'hardware')).apply_transform(T))
 tool=tool-solid(loadpart(k))
 target=path(k,'guarded')
 print('cut', (base^tool).volume(),'guards', ((base^tool)^guards(k)).volume(),flush=True)
 u,e,lost=export(k,base-tool,target);u.vertices[:,2]-=float(u.bounds[0,2]);u.export(target)
 print('loss',sum(lost),'eps',e,'target vol',u.volume,flush=True)
 run(k,['guarded'],grids[k])
if __name__=='__main__':
 if not (D/'arc.npz').exists():cutter()
 build(float(sys.argv[1])if len(sys.argv)>1 else .84)
