from package import *
from markdown_it import MarkdownIt
import re
def chart():
 z=read(E/'margin.json')
 s=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 285" role="img" aria-label="同一上限下的 P1 与 P2 限幅比例" style="width:100%;font-size:15px;fill:#254245">']
 for n in range(0,26,5):
  y=228-7.6*n
  s.append(f'<path d="M68 {y}h656" stroke="#dde7e5"/><text x="55" y="{y+5}" text-anchor="end">{n}%</text>')
 for i in range(10):
  x=68+i*72
  s.append(f'<text x="{x}" y="253" text-anchor="middle">{100-2.5*i:g}%</text>')
 for k,col,t in [('p1','#b64d1e','P1'),('balance','#00796e','P2')]:
  xs=[w for w in z if w['case']==k and w['ratio']>=.775]
  pts=[(68+i*72,228-7.6*a['sat'])for i,a in enumerate(xs)]
  s.append('<polyline fill="none" stroke="'+col+'" stroke-width="3" points="'+' '.join(f'{x},{y}'for x,y in pts)+'"/>')
  for (x,y),a in zip(pts,xs):
   s.append(f'<circle r="4.2" cx="{x}" cy="{y}" fill="{col}"><title>{t} · 额定值 {a["ratio"]*100:g}% · 限幅 {a["sat"]:.3f}%</title></circle>')
  s.append(f'<text x="735" y="{y+4}" fill="{col}" font-weight="700">{t}</text>')
 s.append('<text x="390" y="280" text-anchor="middle">可用力矩占额定值的比例</text><text x="68" y="21" font-weight="600">整机至少一轴达到上限的时间占比</text></svg>')
 return ''.join(s)
def generate():
 css="""*{box-sizing:border-box}body{font:16px/1.8 -apple-system,BlinkMacSystemFont,'PingFang SC','Microsoft Yahei',sans-serif;background:#f3f5f1;color:#122f32;margin:0}main{max-width:1040px;padding:32px clamp(15px,4vw,58px) 52px;background:#fff;margin:auto}h1{font-size:clamp(25px,4vw,41px);line-height:1.26;margin:15px 0 21px}h2{margin:42px 0 14px;line-height:1.45;border-top:1px solid #dbe7df;padding-top:20px;font-size:24px}a{color:#006d63;text-decoration-thickness:1px;text-underline-offset:4px}img,video{width:100%;display:block;border-radius:10px}figure{margin:18px 0}table{border-collapse:collapse;width:100%;font-size:15px}th,td{padding:10px 12px;border-bottom:1px solid #e2eae5}th{color:white;background:#174344;text-align:left}tr:nth-child(even){background:#f1f7f5}li{margin-bottom:12px}section{display:grid;grid-template-columns:1fr 1fr;gap:12px}pre{overflow:auto;background:#edf3f2;padding:14px;font-size:14px}nav{font:600 13px/1.6 system-ui;color:#467471;letter-spacing:1px}strong{color:#094c47}figure{overflow:auto}main>p:first-of-type{font-size:18px} @media(max-width:650px){section{grid-template-columns:1fr}table{min-width:480px}svg{min-width:560px}}"""
 md=MarkdownIt('commonmark',{'html':True}).enable('table')
 for src in [K/'README.md',*[K/d/'README.md' for d in ['elastic','hardware','jump','simulation','impact']]]:
  root=src.parent==K
  a=md.render(src.read_text()).replace('<table>','<figure><table>').replace('</table>','</table></figure>').replace('README.md"', 'index.html"')
  if root:
   a=a.replace('<!--MARGIN-->','<figure>'+chart()+'</figure>').replace('<h2>走路时','<section><video controls muted playsinline preload="none" src="walk.mp4" poster="walk.png"></video><video controls muted playsinline preload="none" src="feet.mp4" poster="feet.png"></video></section><h2>走路时')
  title=src.read_text().splitlines()[0][2:]
  nav='SM30BL　/　15 轴　　·　　2026.12.12' if root else '<a href="../index.html">← 返回整机对照</a>'
  (src.parent/'index.html').write_text(f'<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>{title}</title><style>{css}</style><main><nav>{nav}</nav>{a}</main></html>')
if __name__=='__main__':generate()
