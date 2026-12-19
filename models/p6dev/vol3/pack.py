from mixed import *
import zipfile,shutil,csv,io
from datetime import date
def assemble():
 trial=parts();sel=mix();stats=read(D/'results.json');rows=stats['parts']
 for group,files in [('mix',sel),('trial',trial)]:
  sh={k:sha(v) for k,v in files.items()}
  for kind in ['axes','coupled','poses']:
   a=read(D/f'{group}_{kind}.json')
   assert not a['extra'] and a['cad']==sh and not a[kind]['added']
  if group=='mix':
   x=read(D/'poses25.json');assert x['cad']==sh and x['samples']==5920 and not x['added']
   for key,events in read(D/'contact25.json')['poses'].items():
    assert len(events)==x['contacts'][key]
 out=D/'MicroDuck_SM30BL_fit';out.mkdir(exist_ok=True)
 def copy(f,r):
  dest=out/r;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(f,dest)
 for nm in ['README.md','overview.png','逐件审计.csv','index.html','accessories.json','knee_limit.json']:copy(D/nm,nm)
 for p in (F/'licenses').glob('*'):copy(p,p.relative_to(F))
 for rel,item in read(D/'accessories.json').items():
  assert sha(F/rel)==item['sha256'];copy(F/rel,rel)
 act={};tot=0
 with open(out/'打印件清单.csv','w',encoding='utf-8-sig')as fp:
  wr=csv.writer(fp);wr.writerow(['文件','零件','来源','数量','X mm','Y mm','Z mm','墙数','顶层','底层','网格填充 %','支撑','外沿','单件净重 g','装机合计 g','SHA256'])
  for x in rows:
   k=x['id'];f=trial[k];s=k in sel
   assert sha(f)==x['cad'] and s==x['selected']
   A=f.parent.parent/'print'/f.name if s else F/'print'/f.name
   rep=(D/'slices'/sha(A)[:16]if s else F/'checks/slicing')/(k+'.json')
   r=read(rep);assert r['sha256']==sha(A)and not r['skips'] and abs(x['chosen']-r['mass'])<1e-6
   u=r['settings'];m=tr.load(A);assert m.is_volume and m.body_count==1 and m.is_watertight
   copy(A,'print/'+f.name);copy(rep,'slicing/'+rep.name)
   als=['print/'+f.name,x['name'],'三维优化'if s else 'P6G',x['n'],*m.extents.round(3),u['wall_line_count'],u['top_layers'],u['bottom_layers'],round(u['infill_sparse_density'],2),'全域 50°'if r['supports_enabled']else '关',r['adhesion'],round(r['mass'],4),round(r['mass']*x['n'],4),sha(A)]
   wr.writerow(als);tot+=r['mass']*x['n'];act[k]=sha(A)
 assert abs(tot-stats['summary']['chosen'])<1e-6
 names=['print/'+k+'.stl'for k in act]
 assert {str(f.relative_to(out))for f in (out/'print').glob('*.stl')}==set(names)
 (out/'先读.txt').write_text('MicroDuck SM30BL　局部试配　2026-12-13\n\n请先阅读 README.md。按打印件清单.csv 的数量取 print 下的 27 种文件，共 83 件。建议先试印量规和一套关节。\n请勿使用旧 P6G 左头壳，也不要直接使用旧 3MF 分盘。量规与占位样块无需装机。\nindex.html 对照全部 27 种候选，标记“保留 P6G”的 8 种已在本包中替换为原件。\n本版未完成实物验证，不建议整机批打或使用旧策略直接上电。\n')
 def archive(target,tree,paths):
  hashes={};prefix=target.stem
  with zipfile.ZipFile(target,'w',zipfile.ZIP_DEFLATED,compresslevel=4)as z:
   for r,p in sorted(paths.items()):
    if Path(r).name.startswith('.')or r=='SHA256SUMS':continue
    hashes[r]=sha(p);z.write(p,prefix+'/'+r)
   v=''.join(f'{h}  {r}\n'for r,h in hashes.items());z.writestr(prefix+'/SHA256SUMS',v)
   if tree:(out/'SHA256SUMS').write_text(v)
  with zipfile.ZipFile(target)as z:
   assert z.testzip()is None
   for r,h in hashes.items():
    b=z.read(prefix+'/'+r);assert hashlib.sha256(b).hexdigest()==h
    if tree and r.startswith('print/')and r.endswith('.stl'):
     assert act[Path(r).stem]==h;obj=tr.load(io.BytesIO(b),file_type='stl');assert obj.is_watertight and obj.body_count==1 and obj.is_volume
   print(target.name,len(hashes),round(target.stat().st_size/2**20,2),sha(target),flush=True)
 archive(D/(out.name+'.zip'),True,{str(p.relative_to(out)):p for p in out.rglob('*')if p.is_file()})
 R={}
 def add(p,r=None):
  if p.is_file():R[str(p.relative_to(D))if r is None else r]=p
 for typ in ('*.json','*.py','work/*.mjs','*.md','*.csv','view.html.in','index.html','overview.png','upper/*.py','upper/*.json','upper/*.npz','upper/volume/*','upper/t0/*.json','core/data/*.json','core/data/*.npz','limbs/fields/*','limbs/selected/*.json','limbs/fine/*.json','skin/*.npz','skin/*.mjs','skin/alt/*.py','skin/alt/*.json','skin/alt/*.npz','skin/alt/*.md','skin/alt/trials/edge26_66/*.json'):
  for p in D.glob(typ):
   if p.name not in ['inter.py','adjust.py','watchslice.py','zero1.json','zero2.json']:add(p)
 for d in ['limbs','core','skin','upper']:
  for typ in ['*.json','*.md','*.py']:
   for p in (D/d).glob(typ):
    if p.name!='adjust.py':add(p)
 for k,p in trial.items():
  proc=p.parent.parent
  rec=read(proc/'summary.json')[k]
  f=proc/'print'/p.name
  add(p,'all_candidates/cad/'+p.name);add(f,'all_candidates/print/'+f.name)
  add(D/'slices'/sha(f)[:16]/(k+'.json'),'all_candidates/slicing/'+k+'.json')
  add(F/'checks/slicing'/(k+'.json'),'baseline/slicing/'+k+'.json')
  add(F/'print'/p.name,'baseline/print/'+p.name)
  if proc.name=='upper':
   for r in (proc/('t'+str(rec['tag']))).glob('*.json'):
    if k in r.name or (k in ['head_L','head_R']and r.name.startswith('test'+k[-1])):add(r)
  if proc.name=='skin':
   for r in (proc/'trials'/rec['record']).glob(k+'*.json'):add(r)
 for p in (F/'licenses').glob('*'):add(p,'licenses/'+p.name)
 for p in (D.parent/'shell_audit/baseline').glob('test*.json'):add(p,'baseline/head/'+p.name)
 for p in (D.parent/'shell_audit').glob('*.py'):add(p,'dependencies/shell_audit/'+p.name)
 for folder in ['alltop/neck','topo/head','topo/body']:
  for p in (D.parent/folder).glob('*.py'):add(p,'dependencies/'+folder+'/'+p.name)
 archive(D/'MicroDuck_SM30BL_study.zip',False,R)
if __name__=='__main__':assemble()
