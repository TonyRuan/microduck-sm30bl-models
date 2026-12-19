from legacy import *
A=(ROOT/"agile_hardware/frame/cut.py").read_text();exec(A[A.index("def envelope"):A.index("def build(")])
def blanks():
 k='head_carrier'
 source=ROOT/f'compact_small/reference/head_stiffener_stock/{k}.stl'
 raw=tm.load(source)
 ed=original_edges(raw.bounds[0]-3,raw.bounds[1]+3,1.)
 orig=tm.load(source_path(k));stock=inside_grid(raw,ed);org=inside_grid(orig,ed)
 d0=edt(~org);depth=edt(stock)
 x,y,z=np.meshgrid(*[(a[:-1]+a[1:])*.5 for a in ed],indexing='ij')
 keep=(depth<=2.9)|(d0<=3.4)|(np.abs((x+y+z)%23-11.5)<1.6)
 return stock&~keep,ed,raw
if __name__=='__main__':
 k='head_carrier';p,ed,g=blanks()
 old=grid(loadpart(k),ed)
 print('old count',p.sum(),(p&old).sum())
 for f in [D/f'prior/full/STL/{k}.stl',D/f'prior/{k}.npz',D/f'prior/stock_{k}.npz']:
  m=tm.load(f)if f.suffix=='.stl'else fromnpz(f)
  print(f.name,(p&grid(m,ed)).sum())
 b=solid(g)
 for t in trim(k):b=b^t;print('trim',(p&grid(mesh(b),ed)).sum())
 np.savez_compressed(D/'carrier_domain.npz',v=mesh(b).vertices,f=mesh(b).faces)
 q=grid(mesh(b),ed);full=grid(tm.load(D/f'prior/full/STL/{k}.stl'),ed)
 base=grid(fromnpz(D/'opened/gross.npz'),ed)
 m=loadpart(k);v=np.argwhere(p)+(np.array([e[0]for e in ed])+.5)
 inside=np.all((m.bounds[0]<v)&(v<m.bounds[1]),axis=1)
 candidates={f.parent.name:int((grid(tm.load(f).apply_transform(pose(k)),ed)&p&~old).sum())for f in (D/'candidates').glob('o*/head_carrier.stl')}
 retained=[int((p&~grid(mesh(z),ed)).sum())for z in trim(k)]
 rec=dict(historical_mask_centres=int(p.sum()),occupied_P6F=int((p&old).sum()),pruned_by_XY_XZ=retained,
     available_inside_trimmed_envelope=int((p&q&~old).sum()),P6F_outside_trimmed_envelope=int((p&old&~q).sum()),
     before_envelope_after_service=int((p&~old&full).sum()),also_inside_world_AABB=int(((~old&full)[p]&inside).sum()),
     designable_after_insertion_tools_ports_print_bounds=int((p&~old&base).sum()),retained=candidates)
 save(D/'carrier_space.json',rec);print(rec)
