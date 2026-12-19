from pathlib import Path
import sys
here=Path(__file__).resolve().parent
root=here/'P6R'
src=here.parents[1]/'p4dev/main'
sys.path.insert(0,str(src))
from doc import *
for p in root.rglob('*.md'):
 if 'licenses' in p.parts:continue
 htmlpage(p,root)
 f=p.with_name("index.html" if p.stem=="README" else p.stem+".html")
 s=f.read_text().replace('MICRODUCK　/　P4','MICRODUCK　/　P6R').replace('SM30BL　·　FDM','SM30BL　·　起身训练')
 if f==root/'index.html':
  for png,mp4 in [('fr0_pair','comparison'),('fr','getup')]:
   s,n=re.subn('<p><img src="video/'+png+r'\.png" alt="[^"]+" /></p>','<video preload="metadata" poster="video/'+png+'.png" controls playsinline src="video/'+mp4+'.mp4"></video>',s)
   assert n==1
  s=s.replace('<h2>同一姿势，新旧动作并排看</h2>','<div class="numbers"><div>旧版站稳且无额外干涉<b>14 / 64</b></div><div>新版站稳且无额外干涉<b>46 / 64</b></div><div>标准姿势站稳<b>8 / 8</b></div></div><h2>同一姿势，新旧动作并排看</h2>')
 f.write_text(s)
s=(src/'pack.py').read_text().split('\ndocs()')[0].replace("'.pyc','.tmp'","'.pyc','.tmp','.so','.dylib'")
exec(s)
(here/'P6R_SHA256SUMS').write_text(package(root))
