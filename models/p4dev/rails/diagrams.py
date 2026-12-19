import illustration as art
from illustration import *
from bolts import *
from check import setup
import os
out=D/'deliver';out.mkdir(exist_ok=True)
ms=setup(D/'c')
def shifted(m,delta):return m.copy().apply_translation(np.asarray(delta))
def info(x,y,s,l1,l2,c=navy,n=None):
 if n:tag(x,y+15,n,c)
 text(x+(40 if n else 0),y,s,31,c,True)
 text(x+(40 if n else 0),y+53,l1,25,body)
 text(x+(40 if n else 0),y+95,l2,25,body)
def col(n):return orange if 'front'in n else accent if 'back'in n else navy
def front():
 page('MICRODUCK   /   SM30BL     •     C 版训练护杠','先认方向，再装横撑','示意只画左侧，右侧按对应文件镜像装配','01   /   03')
 panel((56,183,1050,1150));panel((1076,183,1744,1150),shade)
 sur=[(stock('body_L'),grey),(stock('body_R'),grey),(tm.load(D.parent/'battery/rear_tray.stl'),steel)]
 parts=sur+[(ms['L_yoke'],navy)]+[(ms['L_'+k],col(k))for k in padx]+[(tm.load(D/'c/bolts_L.stl'),gold)]
 q=view(parts,(88,246,1022,1054),(.14,1,.52))
 text(98,206,'前方  +X',25,orange,True);text(1001,206,'电池托  -X',25,accent,True,'ra')
 leader(q(p['rails']['L_front'][7]),(245,773),'A',orange);leader(q(p['rails']['L_back'][5]),(792,654),'B',accent)
 leader(q([0,137,219]),(520,437),'C',navy)
 text(108,1085,'灰色为原机和电池托，金色为金属紧固件。',24,muted)
 info(1137,236,'短端朝下的前弧','文件名含 front。后续用 3 颗','M3×20 加螺母与横撑配对。',orange,'A')
 info(1137,441,'高端位于后方的后弧','文件名含 back。两片弧板的','定位凸台都朝横撑。',accent,'B')
 info(1137,646,'三点固定的横撑','文件名含 yoke。两孔端靠前，','单孔端对准后托上方孔。',navy,'C')
 line([(1125,846),(1690,846)],'#B7CBCE')
 text(1133,879,'先装机身和后托，再逐侧换螺钉。',27,navy,True)
 text(1133,946,'装配和试转前断电，托稳机身。',25,body)
 text(1133,993,'两侧弧板与脚、腿不相连。',25,body)
 text(1133,1040,'平地行走时弧板应悬空。',25,body)
 bottom('单位均为 mm。图中隐藏腿、头颈、电池、电控和部分固定件，便于辨认安装关系。')
 savepng(out/'01_overview.png')
def mount():
 page('MICRODUCK   /   SM30BL     •     C 版训练护杠','横撑的三个固定点','左侧近景   /   先换外侧两孔和后托上孔','02   /   03')
 panel((56,185,1744,690));panel((56,711,890,1152),shade);panel((909,711,1744,1152),shade)
 sur=[(stock('body_L'),grey),(tm.load(D.parent/'battery/rear_tray.stl'),steel)]
 hardware=[(m,gold if 'spacer'in n else orange)for n,m in ms.items() if n.startswith(('L_hip_','L_rear_'))]
 q=view(sur+[(ms['L_yoke'],navy)]+hardware,(72,194,985,676),(.48,1.,.95))
 leader(q([45,47.5,214.45]),(245,238),'1',orange)
 leader(q([-57.33,57.9,211.55]),(855,238),'2',accent)
 text(1028,235,'沿外侧向内滑入横撑',33,navy,True)
 for i,l in enumerate(['先把 3 个铝套放入原沉孔。','横撑前端稍向前让开铝套，','到位后靠紧 3 个端面。','先轻旋入 3 颗新螺钉，确认无缝，','再交替锁紧。旧螺钉留作拆杠复原。']):text(1028,313+58*i,l,26,body)
 def stack(row,Y,lens,titles):
  x=112 if row==1 else 966
  tag(x,Y-65,row,orange if row==1 else accent)
  text(x+40,Y-80,'髋偏航前脸外列 × 2'if row==1 else'后托上孔 × 1',31,navy,True)
  # fastener and spacer silhouette in a section through the screw axis
  X=x+45;u=22.;p0=X;fill=[steel,'#E9B047',navy]
  for i,(L,z)in enumerate(zip(lens,titles)):
   w=L*u
   for s in [-1,1]:
    yy=Y+70.;a,b=sorted([yy+s*17,yy+s*(38 if i==1 else 55)])
    art.draw.rectangle(xy((X,a,X+w-2,b)),fill=fill[i])
   text(X+w*.5,Y-16,z,20,navy,True,'ma');X+=w
  art.draw.rectangle(xy((p0,Y+58,X,Y+82)),fill=orange);art.draw.rounded_rectangle(xy((X,Y+35,X+38,Y+105)),radius=9*S,fill=orange)
  text(X+52,Y+54,'头',23,orange,True)
  text(x,Y+154,'M3×25 取代 M3×8，螺钉由前向后。'if row==1 else'M3×25 取代 M3×14，螺钉由外向内。',24,body)
  text(x,Y+201,'同侧内列两颗保持原样。'if row==1 else'穿过横撑后端的通道锁紧，保留下孔。',24,body)
 stack(1,847,[8,10,7],['原段 8','铝套 10','横撑 7'])
 stack(2,847,[14,6,5],['原段 14','铝套 6','横撑 5'])
 bottom('原段是从原螺钉头底面算起的长度，包含穿过机壳的部分。铝套外径 5.5，内径 3.2。安装时不要另加垫片。')
 savepng(out/'02_mount.png')
def wings():
 page('MICRODUCK   /   SM30BL     •     C 版训练护杠','定位凸台朝内，三个螺母留在横撑背面','前后各一组   /   每侧 6 颗 M3×20','03   /   03')
 panel((56,185,930,1150));panel((952,185,1744,1150),shade)
 sub=[(ms['L_yoke'],navy),(shifted(ms['L_front'],[0,30,0]),orange)]
 for n,m in ms.items():
  if n.startswith('L_front_'):
   if 'nut'in n:sub.append((shifted(m,[0,-1,0]),gold))
   else:sub.append((shifted(m,[0,56,0]),gold))
 anchor=[(tm.creation.box([54,90,47]).apply_translation([42,161,207]),gold)]
 q=view(sub,(72,206,915,789),(.93,.62,.6),anchor=anchor)
 leader(q([41,142,208]),(402,285),'1',navy)
 leader(q([41,173,208]),(537,727),'2',orange)
 leader(q([56,205,214]),(772,299),'3',accent)
 text(102,833,'装配顺序',31,navy,True)
 for i,l in enumerate(['①  先把横撑固定在机身上。','②  前弧板的定位凸台贴合横撑凹槽。','③  外侧穿入螺钉，内侧扶住螺母锁紧。','后弧板和右侧也按这个顺序装。']):text(105,887+51*i,l,25,body)
 text(1003,229,'看一眼内侧',32,navy,True)
 sub2=[(ms['L_yoke'],navy),(ms['L_front'],orange),(ms['L_back'],accent)]
 sub2.extend((m,gold)for n,m in ms.items() if n.startswith(('L_front_','L_back_')))
 anchor2=[(tm.creation.box([143,41,39]).apply_translation([-3,129,208]),gold)]
 view(sub2,(987,314,1701,706),(.07,-1,.39),anchor=anchor2,bg=shade)
 text(1001,748,'上排的螺母从上方送入，',26,body)
 text(1001,796,'下排从下方送入，避开斜撑。',26,body)
 line([(1001,860),(1687,860)],'#B7CBCE')
 text(1001,903,'装好后检查',29,navy,True)
 for i,l in enumerate(['每处 7 厚弧板 + 9 厚横撑 + 2.4 厚螺母。','螺钉约露头 1.6，孔口无裂纹。','手动检查动作范围后，再低速试验。']):text(1001,967+47*i,l,24,body)
 bottom('图中只画装配方向。螺纹、内六角孔均以简化外形表示。若出现螺柱空转、外壳开裂或撑条翘曲，立即停用。')
 savepng(out/'03_wings.png')
if __name__=='__main__':front();mount();wings()
