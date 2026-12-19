from pathlib import Path
import sys
here=Path(__file__).resolve().parent
src=here.parent/'p4dev/main'
sys.path.insert(0,str(src))
from doc import *
s=(src/'pack.py').read_text().split('\ndocs()')[0].replace("'.pyc','.tmp'","'.pyc','.tmp','.so','.dylib'")
exec(s)
sums=[]
for sub in ['P6_First_Print','P6B_FDM','P6']:
 root=here/sub
 for p in root.rglob('*.md'):
  if 'licenses'in p.parts:continue
  htmlpage(p,root)
  f=p.with_name('index.html'if p.stem=='README'else p.stem+'.html')
  s=f.read_text().replace('MICRODUCK　/　P4','MICRODUCK　/　P6B')
  if sub=='P6'and f==root/'index.html':
   for png,mp4 in [('ff','getup'),('challenge','limit'),('afterwalk','walk')]:
    s,n=re.subn('<p><img src="media/'+png+r'\.png" alt="[^"]+" /></p>','<video preload="metadata" poster="media/'+png+'.png" controls playsinline src="media/'+mp4+'.mp4"></video>',s)
    assert n==1
   s=s.replace('<h2>八种姿势的完整过程</h2>','<div class="numbers"><div>指定入口站稳<b>8 / 8</b></div><div>新扰动站稳<b>11 / 40</b></div><div>60 秒平地行走<b>4.491 m</b></div></div><h2>八种姿势的完整过程</h2>')
  f.write_text(s)
 if check(root):continue
 if 'build'in sys.argv:sums.append(package(root))
if len(sums)==3:(here/'P6_SHA256SUMS').write_text(''.join(sums))
