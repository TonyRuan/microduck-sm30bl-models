from init import *
from markdown_it import MarkdownIt
import numpy as np,zipfile,tempfile,re,urllib.parse
mini=D.parent/'P3_左踝首件'
def pages():
 css=(R/'p2study/MicroDuck_P2/index.html').read_text().split('<style>',1)[1].split('</style>')[0]
 md=MarkdownIt('commonmark',{'html':True}).enable('table')
 for book in [mini,K]:
  for src in book.rglob('*.md'):
   if 'licenses' in src.parts:continue
   f=src.parent/('index.html'if src.stem in ('README','先读')else src.stem+'.html')
   page=src.read_text()
   def sub(m):
    t=m[1]
    if 'licenses' in t or '://'in t:return m[0]
    return ']('+t.replace('README.md','index.html').replace('.md','.html')+')'
   page=md.render(re.sub(r'\]\(([^)]+\.md)\)',sub,page))
   page=page.replace('<table>','<figure><table>').replace('</table>','</table></figure>')
   page=page.replace('<!--WALK-->','<section><video controls muted playsinline preload="none" poster="walk.png" src="walk.mp4"></video><video controls muted playsinline preload="none" poster="feet.png" src="feet.mp4"></video></section>')
   page=page.replace('<!--JUMP-->','<video controls muted playsinline preload="none" poster="jump.png" src="jump.mp4"></video>')
   title=src.read_text().splitlines()[0].lstrip('# ')
   nav='MICRODUCK　/　SM30BL　　 P3　·　2026.12.12'if src.parent==book else '<a href="../index.html">← P3 整机</a>'
   f.write_text(f'<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>{title}</title><style>{css} img{{max-height:950px;object-fit:contain}} video{{background:#183e42}} td{{vertical-align:top}} </style><main><nav>{nav}</nav>{page}</main></html>')
  for path in book.rglob('*.html'):
   for z in re.findall('(?:href|src)="([^"]+)"',path.read_text()):
    if '://'in z:continue
    ref=path.parent/urllib.parse.unquote(z.split('#')[0])
    assert ref.exists(),(path,z)
def verify():
 for n in ['sweep_tuned','sweep_straight']:assert len(read(E/(n+'.json')))==67
 for n in ['surface_checks','extra_surfaces']:
  assert all(v['clashes']==0 for v in read(E/(n+'.json')).values())
 for r0 in table(K/'打印件清单.csv')[1:]:assert sha(K/r0[0])==r0[-1]
 weights=read(E/'mass.json')
 assert abs(read(E/'manufacturing.json')['net_solo_g']-sum(q['mass_g']for q in weights if q['key'] in num))<.01
 for part in read(K/'hardware/assembly.json')['sources']:
  assert any(v.name==part+'.stl'and sha(v)==read(K/'hardware/assembly.json')['sources'][part]for v in (S/'assets').rglob('*.stl')),(part,'CAD')
 for n in ['tuned','straight','sprint']:
  q=read(E/('balance_'+n+'.json'));assert q['stop']=='time' and q['sec']==20
  a=np.load(E/('balance_'+n+'.npz'))
  assert a['torque'].shape==(20000,15) and a['qpos'].shape==(1001,22)
  assert np.max(abs(a['torque']))<=.98066501
 for z in ['*.json','*.py','*.xml','*.csv','*.html','*.md']:
  for path in K.rglob(z):
   assert '/Users/lufather' not in path.read_text(),path
 assert len(list((K/'guide').glob('step_*.png')))==37
 assert len(list(L.glob('*.3mf')))==13
 assert len(list(P.glob('*.stl')))==27
def archive(folder,tmp):
 files=[p for p in sorted(folder.rglob('*'))if p.is_file()and p.name not in ('.DS_Store','SHA256SUMS') and '__pycache__'not in p.parts]
 s=folder/'SHA256SUMS';s.write_text(''.join(sha(f)+'  '+str(f.relative_to(folder))+'\n'for f in files))
 fzip=folder.with_suffix('.zip')
 with zipfile.ZipFile(fzip,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=4) as z:
  for f in files+[s]:z.write(f,str(f.relative_to(folder.parent)))
 with zipfile.ZipFile(fzip)as z:z.extractall(tmp)
 for f in files+[s]:assert sha(f)==sha(tmp/f.relative_to(folder.parent))
 digest=sha(fzip)
 Path(str(fzip)+'.sha256').write_text(digest+'  '+fzip.name+'\n')
 print(folder.name,len(files),fzip.stat().st_size,digest)
if __name__=='__main__':
 pages();verify()
 root=Path(tempfile.mkdtemp(prefix='microduck-p3-'));archive(mini,root);archive(K,root)
 (D/'tested.txt').write_text(str(root/K.name))
