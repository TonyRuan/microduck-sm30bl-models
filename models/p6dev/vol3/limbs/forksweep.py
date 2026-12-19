from overlap import *
if __name__=='__main__':
 a,b,g,k,j,T=setup()
 assert g.node[k]==g.node[j]==8
 rejected_file=D/'rejected_F02/cad'/f'{keys[2]}.stl'
 rejected=solid(tm.load(rejected_file)) if rejected_file.exists() else None
 cand=solid(tm.load(D/'cad'/f'{keys[2]}.stl'))
 old=solid(a.old)
 stats={}
 for name,shape in [('P6G',old),('rejected',rejected),('final',cand)]:
  if shape is None:
   if (D/'bridge.json').is_file():stats[name]=read(D/'bridge.json').get(name)
   continue
  q=shape^b
  stats[name]=dict(collision_mm3=q.volume(),collision_bounds=list(q.bounding_box()) if q.volume()>.001 else None)
 r=cand-old
 stats.update(new_total_mm3=r.volume(),new_vs_bridge_mm3=(r^b).volume(),min_to_main_refill_mm=max(r.decompose(),key=lambda p:p.volume()).min_gap(b,80),cad_sha=sha(D/'cad'/f'{keys[2]}.stl'))
 print(stats)
 write(D/'bridge.json',stats)
