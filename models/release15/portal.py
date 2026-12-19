from common import *
from markdown_it import MarkdownIt
from html import escape
from urllib.parse import unquote
import re
css="""
*{box-sizing:border-box}body{margin:0;background:#f3f5f2;color:#153134;font:17px/1.75 -apple-system,BlinkMacSystemFont,"PingFang SC","Microsoft YaHei",sans-serif}
nav{background:#122e32;color:#fff}nav div,main,footer{margin:auto;width:min(1080px,94vw)}nav div{display:flex;flex-wrap:wrap;align-items:baseline;gap:8px 26px;padding:20px 0}nav a{color:#e9f7f3;text-decoration:none;font-size:.96rem}nav a:first-child{font-weight:700;font-size:1.3rem;margin-right:auto;letter-spacing:.025em;color:#94dfd5}
main{background:#fff;border:1px solid #e1e9e5;border-radius:16px;margin-top:30px;padding:clamp(16px,4vw,52px)}h1,h2,h3{line-height:1.35;letter-spacing:-.02em}h1{font-size:clamp(27px,3vw,42px);margin-top:0}h2{border-top:1px solid #d8e3df;padding-top:25px;margin-top:40px;font-size:1.5rem}h3{font-size:1.15rem;color:#1a5952}p,li{overflow-wrap:anywhere}li{margin:10px 0}li::marker{color:#00796c;font-weight:600}
a{color:#006d63;text-underline-offset:4px;text-decoration-color:#85b6ae}a:hover{color:#be4b25}img,video{display:block;margin:16px auto;max-width:100%;height:auto;border-radius:12px}video{background:#112b2e;width:100%}
table{width:100%;border-collapse:collapse;font-size:.935rem;line-height:1.5}th,td{border-bottom:1px solid #dce6df;padding:12px 14px;text-align:left;min-width:5em}th{background:#ecf4f0;white-space:nowrap}tbody tr:nth-child(even){background:#f7f9f8}.scroll{overflow:auto}code,pre{font:14px/1.7 ui-monospace,monospace;background:#f0f5f2;color:#0a5149}pre{overflow:auto;padding:18px}footer{padding:18px 0 60px;font-size:14px;color:#45605d}.runs{padding:0;display:grid;grid-template-columns:repeat(auto-fit,minmax(min(260px,100%),1fr));gap:10px}.runs label{padding:14px 16px;border:1px solid #d1ded9;border-radius:10px;display:flex;align-items:center;gap:16px}.runs input{width:21px;height:21px;accent-color:#006b61}.runs label:has(:checked){background:#e1f3ed}small{font-size:.83rem;color:#486761}summary{cursor:pointer}strong{color:#103c38}
@media print{body,main{background:white;border:none;margin:0;width:100%;padding:0}body{font-size:10pt}nav,footer,video{display:none}h2{break-after:avoid}img,table,figure,tr{break-inside:avoid}img{max-height:70vh}a{color:#123;text-decoration:none}}
"""
md=MarkdownIt('commonmark',{'html':False}).enable('table')
def page(f):
 root=os.path.relpath(K,f.parent)+'/'
 def file_link(m):
  url=m.group(1)
  if url.startswith('http'):return m.group()
  if (f.parent/unquote(url)).resolve()==K/'README.md':return 'href="'+root+'index.html"'
  if 'licenses/'in url:return m.group()
  return 'href="'+url[:-3]+'.html"'
 html=md.render(f.read_text()).replace('<table>','<div class="scroll"><table>').replace('</table>','</table></div>').replace('<img ','<img loading="lazy" ')
 html=re.sub(r'href="([^"]+\.md)"',file_link,html)
 title=escape(f.read_text().splitlines()[0].lstrip('# '))
 links=[('index.html','MicroDuck  /  P1'),('index.html#plates','打印'),('guide/module.html','装一轴'),('guide/hips.html','双髋'),('guide/README.html','总装'),('guide/pictures.html','分步图'),('验证报告.html','验证与仿真')]
 nav=''.join(f'<a href="{root}{u}">{n}</a>'for u,n in links)
 if f==K/'README.md':
  raw=table(K/'分盘清单.csv')[1:]
  tray='<h2 id="plates">打印进度　<span id="done">0 / 15</span></h2><p>每格代表一次打印。勾选后可打印本页保留记录，浏览器允许时也会在此设备保存。</p><div class="runs">'
  order=[*range(6),5,5,*range(6,13)]
  for i,j in enumerate(order):
   file,n,c,items,pf,_,_,grams,*_=raw[j]
   k=Path(file).stem[:2]+(f' · {i-4}/3' if j==5 else '')
   tray+=f'<label><input type="checkbox" id="p{i}"><span><a href="{file}" download>{k}　{n}</a><br><small>{items} 件　约 {float(grams):.0f} g<br>{pf}</small></span></label>'
  tray+='''</div><script>
let boxes=Array.from(document.querySelectorAll('.runs input'))
function update(){document.getElementById('done').textContent=boxes.filter(b=>b.checked).length+' / 15'}
for(const box of boxes){const k='microduck-P1-1212-'+box.id
try{box.checked=localStorage.getItem(k)==='1'}catch(e){}
box.addEventListener('change',()=>{update();try{localStorage.setItem(k,box.checked?'1':'0')}catch(e){}})}
update()
</script>'''
  html=html.replace('<h2>切片设置</h2>',tray+'<h2>切片设置</h2>')
  assert 'id="plates"' in html
 if f==K/'guide/README.md':
  html=html.replace('<h2>装配顺序</h2>','<h2>装配顺序</h2><video controls preload="metadata" src="assembly.mp4"></video>')
 if f==K/'验证报告.md':html=html.replace('<h2>步行表现</h2>','<h2>步行表现</h2><video controls preload="none" poster="walk.png" src="walk.mp4"></video>')
 target=K/'index.html' if f==K/'README.md' else f.with_suffix('.html')
 target.write_text('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>'+title+'</title><style>'+css+'</style><body><nav><div>'+nav+'</div></nav><main>'+html+'</main><footer>SM30BL　/　P1　　 工程样机　 ·　 毫米　 ·　 100%　　 <a href="'+root+'guide/五金清单.csv">五金清单</a>　 <a href="'+root+'分盘图.png">分盘图</a></footer></body></html>')
if __name__=='__main__':
 for f in K.rglob('*.md'):
  if 'licenses' not in f.parts:page(f)
