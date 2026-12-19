from release import *
import importlib.util
def release():
 level=.425
 cuts=output(level);path=D.parent/'models/face.stl'
 if path.exists():
  from tempfile import TemporaryDirectory
  with TemporaryDirectory(dir=D) as d:
   check=Path(d)/'face.stl';m=publish(cuts,check)
   assert check.read_bytes()==path.read_bytes(),"Existing face does not match this run"
 else:
  path.parent.mkdir(exist_ok=True);m=publish(cuts,path)
 stockd=tm.load(P/'P6D_FDM/print/face.stl')
 plan=sections(m)[1:]
 before=sections(stockd)[1:]
 assert len(plan)==len(paths)+len(cuts)-1
 report=dict(method='Q4 membrane SIMP with density filter and optimality criteria',extraction_level=level,n_cuts=len(cuts),min_spacing_mm=gap(cuts),edge_min_mm=min(p.distance(outline.exterior) for p in cuts),new_cut_area_mm2=sum(p.area for p in cuts),assembly_protected_boss_radii_mm=7.15,volume_P6B=stock.volume,volume_P6D=stockd.volume,volume_result=m.volume,watertight=m.is_watertight and m.is_volume,components=m.body_count,extents_mm=m.extents.tolist(),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
 for dx in [.68,.43]:
  r=score([],dx,True)
  for v,cuts2 in [('P6D',before),('result',plan)]:report['Q4_'+str(dx)+'_'+v]=(r/score(cuts2,dx,True)).tolist()
 spec=importlib.util.spec_from_file_location('legacy',P/'light/face/design.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
 for dx in [.68,.43]:
  fea=mod.testgrid(dx)
  for v,cuts2 in [('P6D',before),('result',plan)]:report['CST_'+str(dx)+'_'+v]=fea(s.union_all(cuts2)).tolist()
 print(report,flush=True)
 (D/'summary.json').write_text(json.dumps(report,indent=1))
if __name__=='__main__':release()
