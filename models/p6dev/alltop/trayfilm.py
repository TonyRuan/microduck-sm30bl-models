from document import *
import manifold3d as md,trimesh as tm
from shapely.geometry import Polygon
from PIL import Image,ImageDraw,ImageFont
def profile(m):
 solid=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
 poly=Polygon()
 for ring in solid.transform(np.eye(3,4)[[2,0,1]]).slice(24).to_polygons():poly=poly.symmetric_difference(Polygon(ring[:,::-1]).buffer(0))
 return poly
def rings(poly):
 if poly.is_empty:return
 if poly.geom_type=='Polygon':
  for r in (poly.exterior,*poly.interiors):yield [xy(*p) for p in r.coords]
 else:
  for g in poly.geoms:yield from rings(g)
def xy(x,z):return [round((x+122)*4,3),round((222-z)*4,3)]
def path(poly):
 return ''.join('M'+' '.join(f'{x},{y}'for x,y in q)+'Z'for q in rings(poly.simplify(.013)))
a=profile(tm.load(O/'assets/rear_tray.stl'));b=profile(tm.load(S/'assets/rear_tray.stl'))
stock=profile(tm.Trimesh(**np.load(D/'core/rear_tray_blank.npz')))
assert len(a.interiors)==12 and len(b.interiors)==3
q=np.load(D/'core/rear_tray.npz');r=read(D/'core/summary.json')['rear_tray']
assert np.ptp(q['density'][0])<1e-8 and q['density'].shape==(32,2478)
w=4*r['optimization_dx_mm']
indices=np.nonzero(q['ids1']>=0);ix=q['ids1'][indices]
cells=[xy(x,z)for x,z in zip(q['u1'][indices],q['v1'][indices])]
rho=(255*q['density'][:,ix]).round().astype(int).tolist()
def shade(u):
 v=np.array([[241,154,73],[250,241,208],[5,77,83]])
 return '#'+''.join('%02x'%round(np.interp(u,[0,127.5,255],ch))for ch in v.T)
color=[shade(i)for i in range(256)]
fo='#315a63';add='#00aa86';rim='#b6502b'
im=Image.new('RGB',(2160,1024),'#f7f8f4');dr=ImageDraw.Draw(im)
def t(x,y,s,n,c='#143b41'):
 dr.text((x,y),s,font=ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',n),fill=c,anchor='lt')
t(68,38,'电池后托  /  当旧窗口重新成为可用材料',54)
t(68,119,'同一侧壁截面   Y = 24 mm     ·     设计域内初始密度均为 0.36     ·     两侧共享 2,478 个变量',32,'#4e6b70')
for i,title in enumerate(['原件   /   每侧 12 个窗口','求解   /   第 32 轮材料密度','新版   /   每侧 3 个窗口']):
 x=42+i*700;dr.rounded_rectangle((x,190,x+670,914),26,'white');t(x+32,223,title,36)
 def pt(p):return (x+69+1.33*p[0],295+1.33*p[1])
 def drawpoly(poly,c,outline=False):
  for ring in rings(poly.simplify(.013)):
   if outline:dr.line(list(map(pt,ring)),c,2)
   else:dr.polygon(list(map(pt,ring)),c)
 if i==0:
  drawpoly(Polygon(a.exterior),fo)
  for hole in a.interiors:drawpoly(Polygon(hole),'white')
 elif i==1:
  drawpoly(stock,'#cfdbdc')
  for (u,v),h in zip(cells,rho[-1]):dr.rectangle((pt([u-w/2,v-w/2]),pt([u+w/2,v+w/2])),color[h])
 else:
  drawpoly(Polygon(b.exterior),fo)
  for hole in b.interiors:drawpoly(Polygon(hole),'white')
  drawpoly(b.difference(a),add)
  for hole in a.interiors:drawpoly(Polygon(hole),rim,True)
 t(x+34,844,['灰蓝为原件材料，白色为空区','橙色为低密度，深青为高密度','绿色为旧孔内重新保留的材料'][i],29)
t(68,954,'两侧合计在旧孔处保留 5.01 cm³，从其他区域移除 6.84 cm³。相同参数切片，后托净重从 51.96 g 降至 49.68 g。',32)
im.save(D/'tray.png')
page='''<!doctype html><html lang="zh-Hans"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>后托的 32 轮材料分配</title>
<style>*{box-sizing:border-box}body{font:16px/1.6 system-ui,sans-serif;background:#f7f8f4;margin:28px auto;padding:0 3%;max-width:1350px;color:#163e43}small,.muted{color:#527076}h1{font-size:clamp(23px,3vw,36px);margin:6px 0}h3{margin:0}section{display:grid;gap:12px;grid-template-columns:repeat(3,1fr)}article{background:white;border-radius:12px;padding:18px}svg{width:100%;display:block}path{fill-rule:evenodd}header{display:flex;align-items:center;gap:14px;flex-wrap:wrap;margin:20px 0}button{background:#135e58;color:white;font:inherit;border:0;padding:6px 18px;border-radius:6px;cursor:pointer}input[type="range"]{flex:1;min-width:170px}input{accent-color:#007f70}output{font-variant-numeric:tabular-nums}.old{fill:none;stroke:#b6502b;stroke-width:.96;stroke-dasharray:3 1.8}.hide .old{visibility:hidden}.hide #new{fill:#315a63}b{color:#067562}@media(max-width:760px){section{grid-template-columns:1fr}svg{max-height:45vh}article:nth-child(2){order:-1}header{position:sticky;top:0;background:#f7f8f4;padding:6px 0;gap:8px}}</style>
<small>MICRODUCK　/　P6G　/　后托侧壁　·　Y = 24 mm</small><h1>旧孔填回以后，材料去了哪里？</h1>
从完整侧壁开始，用六组载荷重新计算材料分布。拖到第 1 轮，可设计的区域颜色均匀。打开旧孔轮廓，能看到新的支撑穿过以前的空区。
<header><button id="play">播放</button><output id="step"></output><input type="range" id="it" min="1" max="32" value="32" aria-label="求解轮次"><label><input type="checkbox" checked id="see"> 标记旧孔</label></header><section>
<article><h3>原件　P6F</h3><svg viewBox="0 0 400 400"><path fill="#315a63" d="@a"/></svg>每侧 12 个窗口，净重 51.96 g</article>
<article><h3>计算中的材料密度</h3><svg viewBox="0 0 400 400"><defs><clipPath id="dom"><path d="@s" clip-rule="evenodd"/></clipPath></defs><path fill="#cfdbdc" d="@s"/><g id="pixels" clip-path="url(#dom)"></g><path class="old" d="@o"/></svg>橙色越深，密度越低。深青为高密度，灰色为固定区域。</article>
<article><h3>打印件　P6G</h3><svg viewBox="0 0 400 400"><path fill="#315a63" d="@b"/><path id="new" fill="#00aa86" d="@n"/><path class="old" d="@o"/></svg>每侧 3 个窗口，净重 49.68 g。<b>绿色</b>为原窗口内重新保留的材料。</article></section>
<p>两侧原有的 24 个窗口合计恢复约 <b>14.23 cm³</b> 的设计空间。新版有 <b>5.01 cm³</b> 落在旧孔内，同时从别处移除 <b>6.84 cm³</b>。体积来自完整三维实体布尔运算，净重取同参 PETG 切片。后托在六个静载、三套复核网格中最低相对刚度为 P6F 的 118.33%。</p>
<p class="muted">截面取自装配坐标。两侧共享 2,478 个密度变量，单元边长 1.34 mm，滤波半径 5.4 mm。中间显示求解中的连续密度，初始值 0.36，与切片填充率相互独立。最终轮廓按 0.72 阈值、边界与最小特征规则导出。静力筛查不能验证层间强度、冲击或绑带净距。</p>
<script>
const cells=@cells, frames=@frames, colors=@colors, w=@w, by=id=>document.getElementById(id), bar=by('it'), b=by('play')
function show(){
 const j=+bar.value-1, paths=Array(256).fill('')
 cells.forEach(([x,y],i)=>paths[frames[j][i]]+='M'+(x-w/2).toFixed(2)+' '+(y-w/2).toFixed(2)+'h'+w+'v'+w+'h-'+w+'Z')
 by('pixels').innerHTML=paths.map((p,i)=>p?'<path fill="'+colors[i]+'" d="'+p+'"/>':'').join('')
 by('step').textContent='第 '+(j+1)+' / 32 轮'
}
let timer
function stop(){clearInterval(timer);timer=null;b.textContent='播放'}
bar.oninput=()=>{stop();show()}
by('see').onchange=e=>document.body.classList.toggle('hide',!e.target.checked)
b.onclick=()=>{if(timer)return stop();if(+bar.value===32)bar.value=1;show();b.textContent='暂停';timer=setInterval(()=>{bar.value=+bar.value+1;show();if(+bar.value===32)stop()},250)}
show()
</script></html>'''
for k,v in dict(cells=cells,frames=rho,colors=color,w=round(w+.04,3),a=path(a),s=path(stock),b=path(b),n=path(b.difference(a)),o=path(stock.difference(a))).items():page=page.replace('@'+k,v if isinstance(v,str)else json.dumps(v,separators=(',',':')))
(D/'tray.html').write_text(page)
