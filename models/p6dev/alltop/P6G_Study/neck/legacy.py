"""Audit original 1 mm head_finish mask, distinct from exact CAD signed differences."""
from system_base import *
sys.path.insert(0,str(ROOT/'compact_small/skin'))
from head_braces import grid as original_edges,inside_grid,source_path
def audit(k):
 source=ROOT/f'compact_small/reference/head_stiffener_stock/{k}.stl'
 raw=tm.load(source)
 ed=original_edges(raw.bounds[0]-3,raw.bounds[1]+3,1.)
 orig=tm.load(source_path(k));stock=inside_grid(raw,ed);org=inside_grid(orig,ed)
 d0=edt(~org);depth=edt(stock)
 x,y,z=np.meshgrid(*[(a[:-1]+a[1:])*.5 for a in ed],indexing='ij')
 if k=='head_yaw_roll':keep=(d0<6.9)|(depth<2.8)&((y%19<3.)|(np.abs((x-z)%34-17)<1.9))
 elif k=='head_pitch_yaw':keep=(d0<6.)|(depth<2.8)&(abs((x+z)%24-12)<2.)
 else:keep=(depth<=2.9)|(d0<=3.4)|(np.abs((x+y+z)%23-11.5)<1.6)
 if k!='head_carrier':keep&=(depth<=3.4)|(d0<=3.4)|(np.abs((x+y+z)%24-12)<1.6)
 pockets=stock&~keep
 old=grid(loadpart(k),ed);full=grid(fromnpz(D/'opened/gross.npz')if k=='head_carrier'else fromnpz(D/'extra/raw.npz')if k=='head_yaw_roll'else gross(k),ed);now=grid(tm.load(D/f'print/{k}.stl').apply_transform(np.array(read(D/'summary.json')[k]['print_to_assembly'])),ed)
 results=dict(source_sha256=sha(source),link_sha256=sha(source_path(k)),spacing_mm=1.,initial_historical_pocket_centres=int(pockets.sum()),prior_pocket_centres_restored_to_stock=int((pockets&~old&full).sum()),all_added_stock_centres=int((~old&full).sum()),prior_pocket_centres_retained_on_new_piece=int((pockets&~old&now).sum()),all_added_centres_on_new_piece=int((~old&now).sum()))
 # Subdivide the same historical pocket cells so thin fillets are represented.
 added=solid(tm.load(D/f'print/{k}.stl').apply_transform(np.array(read(D/'summary.json')[k]['print_to_assembly'])))-solid(loadpart(k))
 added=md.Manifold.batch_boolean([q for q in added.decompose()if q.volume()>.001],md.OpType.Add)
 refin=4
 ef=[np.linspace(e[0],e[-1],(len(e)-1)*refin+1)for e in ed]
 g=grid(mesh(added),ef)
 ids=np.argwhere(g)//refin
 results.update(fine_spacing_mm=1./refin,all_added_estimate_mm3=float(g.sum()/refin**3),
                legacy_mask_overlap_estimate_mm3=float(pockets[tuple(ids.T)].sum()/refin**3))
 return results
if __name__=='__main__':
 record={}
 for k in parts[:3]:
  record[k]=audit(k);print(k,record[k],flush=True)
 save(D/'legacy.json',record)
