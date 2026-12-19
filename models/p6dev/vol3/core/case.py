from surface import *
k='right_roll_pitch';arr,dx,start=field(k)
for t in [.49,.53,.54,.56,.58,.6,.62]:
 v,f,*_=marching_cubes(arr,t,allow_degenerate=False,spacing=(dx,)*3)
 m=tm.Trimesh(v+start,f)
 if m.volume<0:m.invert()
 neg=solid(m).simplify(.080)
 print(t,'all',round((neg^raw(k)).volume()),'actual',round((cutter(k,t)^raw(k)).volume()),[(round(h.volume()),round((h^raw(k)).volume())) for h in neg.decompose() if abs(h.volume())>60],flush=True)
