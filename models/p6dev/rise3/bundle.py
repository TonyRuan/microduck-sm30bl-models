from pathlib import Path
import sys
here=Path(__file__).resolve().parent
root=here.parent/'P6C';src=here.parents[1]/'p4dev/main'
sys.path.insert(0,str(src))
from doc import *
for p in root.rglob('*.md'):
 if 'licenses' in p.parts:continue
 htmlpage(p,root)
 f=p.with_name("index.html" if p.stem=="README" else p.stem+".html")
 s=f.read_text().replace('MICRODUCK　/　P4','MICRODUCK　/　P6C').replace('SM30BL　·　FDM','SM30BL　·　闭环起身')
 if f==root/'index.html':
  for png,mp4 in [('rescue_fb5','rescue'),('impact_ff4','impact'),('eight','eight'),('limits','limits')]:
   s,n=re.subn('<p><img src="video/'+png+r'\.png" alt="([^"]+)" /></p>',lambda m:'<video preload="metadata" aria-label="'+m[1]+'" poster="video/'+png+'.png" controls playsinline src="video/'+mp4+'.mp4"></video>',s)
   assert n==1
  first='<h2>失败后，自己换个姿势再来</h2>'
  s=s.replace(first,'<div class="numbers"><div>独立测试通过<b>64 / 64</b></div><div>中断后自救通过<b>32 / 32</b></div><div>扩展压力通过<b style="color:#975231">38 / 48</b></div></div>'+first)
  s=s.replace('video{width:100%}','video{width:100%;background:#123735;aspect-ratio:16/9}').replace('min-width:105px','min-width:88px')
 f.write_text(s)
s=(src/'pack.py').read_text().split('\ndocs()')[0].replace("'.pyc','.tmp'","'.pyc','.tmp','.so','.dylib'")
exec(s)
(here.parent/'P6C_SHA256SUMS').write_text(package(root))
