from arrange import *
from PIL import Image, ImageDraw, ImageFont
from collections import Counter
from collections import defaultdict
import hashlib
info=read(E/'plates.json')
def scan():
 per=defaultdict(list); trays=[];partrows=[];stats={}
 sliced=lambda k:read(E/'slicing'/(k+'.json'))
 for p in info:
  k=p['id'];v=sliced(k)
  assert sha(L/(k+'.3mf'))==p['sha256'] and v['sha256']==sha((D/'bed/print'/(k+'_seat.stl')) if k[:2] in ('07','08') else (D.parent/'prod/bed/print'/(k+'.stl')))
  assert not v['skips'] and v['profile']==p['profile']
  n=p['count']
  for a in p['objects']:per[a['type']].append(k[:2])
  c=Counter([z['type']for z in p['objects']])
  trays.append(['plates/'+k+'.3mf',p['label'],n,len(p['objects']),profiles[p['profile']],v['layers'],round(v['mass'],2),round(v['total_g'],2),round(v['total_g']*n,2),round(p['margin'],2),' / '.join(f'{f} ×{m}' for f,m in c.items()),p['sha256']])
 for k in gauge+list(num):
  v=sliced(k); m=mesh(k);u=v['settings'];w=num.get(k,1)
  assert v['sha256']==sha(out(k)) and not v['skips'] and v['profile']==profile(k)
  assert m.is_volume and m.is_watertight and m.body_count==1 and np.max(m.extents)<220
  a=m.section([0,0,1],[0,0,.10])
  area=float(a.to_2D()[0].area)
  assert area>.1
  stats[k]=dict(volume_mm3=m.volume,section_0p1_mm2=area,size_mm=m.extents,components=m.body_count,watertight=m.is_watertight,triangles=len(m.faces),mass=v['mass'],net=w*v['mass'],count=w,sha256=sha(out(k)))
  partrows.append([str(out(k).relative_to(src)),w,' / '.join(dict.fromkeys(per[k])),*[round(x,2)for x in m.extents],u['wall_line_count'],u['top_layers'],'%.1f%%'%u['infill_sparse_density'],'全域50°＋10圈Brim' if v['supports_enabled'] else '关',round(v['mass'],3),round(v['mass']*w,3),round(area,3),v['sha256']])
 csvfile(K/'打印件清单.csv',[['路径','打印件数，含首件','所在盘号','X 毫米','Y 毫米','Z 毫米','墙数','顶底各层','网格填充','支撑和附着','单件净重 g','合计净重 g','距底0.10 mm截面 mm²','SHA256']]+partrows)
 csvfile(K/'分盘清单.csv',[['文件','内容','打印次数','每次件数','每盘设置，墙数 · 顶底各层 · 网格填充率 · 支撑','层数','每盘零件 g','每盘含支撑 g','全部次数含支撑 g','模型离床边 mm','每盘物体','SHA256']]+trays)
 z=dict(plates=len(info),runs=sum(p['count']for p in info),net_solo_g=sum(stats[k]['net']for k in num),net_group_g=sum(sliced(p['id'])['mass']*p['count']for p in info[1:]),filament_with_gauges_g=sum(sliced(p['id'])['total_g']*p['count']for p in info),start_3_g=sum(sliced(p['id'])['total_g']for p in info[:3]),min_distance_bed_mm=min(p['margin']for p in info),min_distance_mm=min(p['gap']for p in info if p['gap']),max_height_mm=max(s['size_mm'][2] for s in stats.values()))
 print(z);print('section',sorted([(round(p['section_0p1_mm2'],1),k) for k,p in stats.items()])[:8], [stats[k]['section_0p1_mm2']for k in ['head_L','head_R']])
 write(E/'manufacturing.json',dict(**z,parts=stats))
def draw():
 W=1896;H=2414
 paper='#F2F4F0';ink='#112D31';muted='#566C69';green='#007C72';hot='#BD5128';line='#CDDAD3'
 image=Image.new('RGB',(W,H),paper);d=ImageDraw.Draw(image)
 @lru_cache(None)
 def font(size):return ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',size)
 def txt(x,y,s,size,col=ink):d.text((x,y),s,font=font(size),fill=col,anchor='lt')
 d.rectangle([0,0,W,217],fill=ink);txt(53,37,'MicroDuck    /    SM30BL    P6B',34,'#91D6CD');txt(49,100,'主机分盘与切片参数',69,'white')
 txt(1016,56,'220 × 220 mm    /    PETG    /    按层打印',33,'white')
 txt(1016,124,'0.4 mm 喷嘴与线宽    ·    0.20 mm 层高',31,'#C0DCD6')
 colors=['#217D79','#DB7840','#60958B','#446579','#997359']
 def plate(p,x,y,size):
  b=3;Q=Image.new('RGB',(b*size,b*size),'#F1F5F2');D1=ImageDraw.Draw(Q);s=b*size/220
  for a in range(20,220,20):
   D1.line((s*a,0,s*a,s*220),'#DEE7E2',2);D1.line((0,s*a,s*220,s*a),'#DEE7E2',2)
  ks=list(dict.fromkeys([o['type']for o in p['objects']]))
  for obj in p['objects']:
   k=obj['type'];m=mesh(k)
   lower,upper=np.array(obj['bounds']);v=m.vertices[:,:2]-m.bounds[0,:2]
   if np.max(abs(upper-lower-m.extents))>.001:v=v[:,::-1].copy();v[:,0]=m.extents[1]-v[:,0]
   v+=lower[:2];v[:,1]=220-v[:,1];v=np.round(v*s).astype(int)
   pts=[tuple(map(int,q))for q in v];color=colors[ks.index(k)%len(colors)]
   for a,c,f in m.faces[m.face_normals[:,2]>0.00001]:D1.polygon((pts[a],pts[c],pts[f]),fill=color)
  image.paste(Q.resize((size,size),Image.Resampling.LANCZOS),(x,y))
  d.rectangle((x,y,x+size,y+size),outline=line,width=2)
 d.rounded_rectangle((45,242,W-45,506),radius=22,fill='white',outline=line,width=2)
 plate(info[0],83,261,226);txt(355,274,'00    配合量规    × 1',38,green);txt(355,348,'先测轴承孔、安装耳和舵盘。',29);txt(355,415,'5 墙   /   顶底各 4 层   /   35%   /   无支撑',27,muted)
 txt(1060,278,'01 – 02    先试装一个完整左踝',34,green)
 txt(1060,348,'03 – 08    先试单髋、颈根接触位置',29)
 txt(1060,415,'先验证颈根和双髋承力面，暂缓整机。',27,muted)
 for i,p in enumerate(info[1:]):
  x=45+i%4*456;y=532+i//4*578;hot05=i==4
  d.rounded_rectangle((x,y,x+438,y+558),radius=17,fill='white',outline=hot if hot05 else line,width=4 if hot05 else 2)
  t=p['id'][:2];txt(x+23,y+22,t+'   '+p['label'],28)
  txt(x+359,y+22,'× '+str(p['count']),28,hot if hot05 else green)
  plate(p,x+36,y+77,365)
  v=read(E/'slicing'/(p['id']+'.json'));u=v['settings']
  txt(x+23,y+469,f"{u['wall_line_count']} 墙   /   顶底各 {u['top_layers']} 层   /   {u['infill_sparse_density']:.1f}%",25)
  txt(x+23,y+515,('全域支撑' if v['supports_enabled']else '无支撑')+f"    ·    每盘约 {v['total_g']:.0f} g",24,muted)
 txt(49,2287,'网格填充。支撑盘按 50° 全域支撑、10 圈外沿估算。3MF 只含模型和摆位，参数须在切片器内设置。',30)
 txt(49,2350,'每盘耗材含支撑与外沿。配色用于区分零件。量规不装机，主机 83 件含合格首件，无护架。',27,muted)
 image.save(K/'分盘图.png')
if __name__=='__main__':scan();draw()
