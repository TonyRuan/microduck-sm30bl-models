"""Cross-check topology output, continuous battery coverage and slicing hashes."""
from extract import *
def summarize(s):
 x=json.load(open(D/f'{s}_0.32.json'));y=json.load(open(D/'t50'/f'body_{s}.json'))
 z=json.load(open(D/f'check_{s}.json'))
 mass={}
 for version in ('P6B_FDM','P6D_FDM','P6E_FDM'):
  p=P/version
  if not p.exists():continue
  a=json.load(open(p/'checks/slicing'/f'body_{s}.json'))
  assert a['sha256']==hashlib.sha256((p/'print'/f'body_{s}.stl').read_bytes()).hexdigest()
  if version=='P6E_FDM':assert a['sha256']==y['sha256']
  mass[version]=dict(sliced_g=a['mass'],filament_g=a['total_g'])
 pack=np.array([[-85.5,0.,130.5],[-45.5,21.5,209.5]])
 vis=[]
 for o in y['openings']:
  a=o['projection']
  ij=[i for i in range(3)if i!=a]
  cap=shp.box(*pack[:,ij].ravel());q=Polygon(o['contour'])
  visible=q.intersection(blocker(s,a)).area
  assert visible<1e-6
  vis.append(dict(axis='xyz'[a],overlap_pack_mm2=cap.intersection(q).area,unblocked_mm2=visible))
 metrics={k:min(min(f[k]['relative_stiffness'])for f in z.values())for k in ('P6D','SIMP')}
 return dict(optimizer={k:v for k,v in x.items() if k!='history'},steps_1_16_44=[x['history'][i][:5]for i in (0,15,43)],geometry={k:v for k,v in y.items()if k!='openings'},battery_exposure=vis,min_relative_static=metrics,slice=mass)
if __name__=='__main__':
 result={s:summarize(s) for s in 'LR'}
 for dx in [1.,1.1,1.2]:
  d=json.load(open(D/f'pair_{dx}.json'))
  print(dx,{k:round(v[2],6) for k,v in d['deflection_mm_rad'].items()})
 (D/'summary.json').write_text(json.dumps(result,indent=1)+'\n')
