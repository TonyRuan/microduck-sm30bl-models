from base import *
sys.path.insert(1,str(D.parent/'rails'))
import illustration as art
from illustration import text,view,page,accent,steel,navy,orange,line,savepng,panel,bottom,muted,shade,body,ivory
names=['腰梁','左髋偏航桥','左髋俯仰桥','右髋偏航桥','右髋俯仰桥']
looks=[(1.,-.7,-.38),(1,-.7,.31),(-.6,.96,.7),(1,.7,.31),(-.6,-.96,.7)]
page('MICRODUCK   /   SM30BL     •     P3   /   P4','五处改形，安装孔和舵机轴线保留','橙色为切除材料，蓝绿色为改形后结构','01   /   01')
for i,(k,name,look)in enumerate(zip(keys,names,looks)):
 x=56+569*(i%3);y=181+495*(i//3);q=read(D/'final'/f'{k}.json')
 panel((x,y,x+548,y+471))
 text(x+24,y+25,name,31,navy,True);text(x+519,y+29,'减 %.2f g'%q['saved_g'],25,accent,True,'ra')
 old=stock(k);s=shape(old);tmp=[]
 for n,d in q['cuts']:
  a=np.linalg.norm(n);v=np.array(n)/a;h=d/a
  removed=s.trim_by_plane(-v,-h)
  if removed.volume()>0:tmp.append((asmesh(removed),orange))
  s=max(s.trim_by_plane(v,h).decompose(),key=lambda v:v.volume())
 new=tm.load(D/'final/cad'/f'{k}.stl')
 view([(new,steel)]+tmp,(x+6,y+103,x+268,y+344),look,anchor=[(old,steel)])
 view([(new,accent)],(x+279,y+103,x+542,y+344),look,anchor=[(old,steel)])
 text(x+139,y+74,'P3   %.2f g'%q['old_mass_g'],24,body,False,'ma')
 text(x+410,y+74,'P4   %.2f g'%q['mass_g'],24,body,False,'ma')
 line([(x+23,y+360),(x+521,y+360)],shade,2)
 text(x+24,y+380,'单独方向最低 %.1f%%    组合最低 %.1f%%'%(100*q['mode_min'],100*q['any_min']),22,body)
 text(x+24,y+419,k,22,muted)
panel((1194,676,1742,1147),shade)
text(1225,710,'PETG 切片净质量',29,accent,True)
text(1225,768,'277.74 g   →   261.90 g',34,navy,True)
text(1225,832,'合计减重 15.84 g，约 5.7%。',25,body)
text(1225,900,'44 处固定孔周围保留原有材料。',24,body)
text(1225,955,'刚度取两套网格中较小的比值。',24,body)
text(1225,1010,'不含支撑、护杠、电池与五金。',24,body)
text(1225,1065,'图中每对零件同视角、同缩放。',24,body)
bottom('静态均匀材料有限元仅用于方案筛选。组合刚度约束来自固定接口的六自由度刚度矩阵，无法推断打印层间强度或跌落寿命。')
savepng(D/'deliver/comparison.png')
