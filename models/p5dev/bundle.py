from pathlib import Path
import sys
here=Path(__file__).resolve().parent
root=here/'MicroDuck_P5'
src=here.parent/'p4dev/main'
sys.path.insert(0,str(src))
from doc import *
for p in root.rglob('*.md'):
 if 'licenses' in p.parts:continue
 htmlpage(p,root)
 f=p.with_name('index.html'if p.stem=='README'else p.stem+'.html')
 s=f.read_text().replace('MICRODUCK　/　P4','MICRODUCK　/　P5').replace('SM30BL　·　FDM','SM30BL　·　仿真验证')
 if f==root/'index.html':
  for png,mp4 in [('right0_unseen','adaptive'),('left1_edge','edge'),('pushF0_walk','walk')]:
   s,n=re.subn('<p><img src="media/'+png+r'\.png" alt="[^"]+" /></p>','<video preload="metadata" poster="media/'+png+'.png" controls playsinline src="media/'+mp4+'.mp4"></video>',s)
   assert n==1
  s=s.replace('<h2>先看没见过的姿态</h2>','<div class="numbers"><div>组合扰动站稳<b>17 / 24</b></div><div>独立测试站稳<b>11 / 16</b></div><div>独立测试同时过限位检查<b>0 / 16</b></div></div><h2>先看没见过的姿态</h2>')
 f.write_text(s)
s=(src/'pack.py').read_text().split('\ndocs()')[0].replace("'.pyc','.tmp'","'.pyc','.tmp','.so','.dylib'")
exec(s)
(here/'P5_SHA256SUMS').write_text(package(root))
