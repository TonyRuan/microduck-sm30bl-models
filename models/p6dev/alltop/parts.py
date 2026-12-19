from sync import *
import csv,base64
names={'head_carrier':'头部承架','trunk':'腰梁','rear_tray':'后托','head_pitch_yaw':'头部俯仰偏航桥','head_yaw_roll':'头部偏航横滚桥','neck_front':'颈前杆','neck_rear':'颈后杆','F01_fixed_saddle':'F01 固定座','F02_moving_fork':'F02 活动叉','F03_drive_cheek':'F03 驱动板','F04_bearing_cover':'F04 轴承压盖'}
for k,v in zip(('yaw_roll','roll_pitch','thigh','shin','foot'),('髋偏航横滚桥','髋横滚俯仰桥','大腿','小腿','脚板')):
 for s,z in [('left','左'),('right','右')]:names[s+'_'+k]=z+v
names.update(dict(head_L='左头壳',head_R='右头壳',face='前面板',body_L='左躯壳',body_R='右躯壳',lower_bill='活动下喙'))
groups={'joint':'单轴模组','neck':'头颈骨架','leg':'腿脚','core':'腰髋与后托','shell':'外壳'}
notes={'trunk':'从旧版未开孔毛坯恢复 8 个椭圆孔和 4 道槽的设计空间，排除工具和螺钉通道。按双髋插头的实际扫掠局部让位。','rear_tray':'取消原先 24 个手工桁架窗口，恢复约 14.23 cm³，保留托耳和绑带通道。载荷下的绑带净距待实测。','head_carrier':'撤销历史周期槽和两条轮廓限制，重新纳入 1,573 个旧孔中心，保留安装和工具通路。','head_pitch_yaw':'恢复可用的周期挖空区，按偏航行程修出局部间隙。与邻桥最小名义间距从约 0.058 增至 0.54 mm。','head_yaw_roll':'放回可用的旧孔区域。插头、驱动板与口部运动包络另行让位。再次求解时排除了横滚与开喙的联合运动包络。','neck':'两端八个孔均为紧固接口，未发现旧减重孔。低密度处开窗并加强边肋，切片反而增重。','yaw_roll':'保留端口、五金与装入扫掠。追溯到早期的内侧腹板已用无孔坯回填，可用区按三维受力重新分配。','roll_pitch':'以实心三角坯和现有运动避让为边界，保留工具入口与安装孔。','thigh':'长槽为插头通路，圆孔为副轴检查口。保留止挡面，增加五组侧跌等效静载筛查。','shin':'八个安装孔与工具路径保留，未发现旧减重孔。按力、力矩及偏载优化连接区。','foot':'保留四个沉孔和每脚 50 个接地位置。两窗版增重，单窗版仅省约 0.03 g，保留原脚板。','F01':'从开孔前的固定座恢复两片侧壁，释放约 455 mm³，按组合力和力矩重新开孔。保留轴承座与防转螺母窝。','F02':'从装配让位修订后的原叉复原底部减重槽，并补入上梁的可用空间。合格版切片略重，更薄版的组合刚度不足。','F03':'螺孔、沉头与中心通孔按功能保留。候选单件只省约 0.025 g，考虑舵盘直接传力与窄边，沿用原驱动板。','F04':'厚 1.7 mm 的压盖需保住轴承压圈与沉头区。迭代后没有留下符合最小尺寸的贯通窗。','shell':'沿用 P6F 已求解的壳体。求解底模为 P6D 参数开窗之前的 P6B。显示的减重相对 P6B，未计入本轮增量。'}
def entries():
 rs=[];ch=read(D/'changes.json')
 for k,cn in names.items():
  b=k not in ch
  if b:
   g='shell';obj=read(A/'checks/change.json')[k]
   before=obj['before_g'];trial=obj['mass_g'];n=1;mode='沿用 P6F'
   desc=notes[g];it=190 if k=='face'else 53 if k=='lower_bill'else 44 if k.startswith('body')else 51
   ratio=None
  else:
   row=ch[k];g=row['group'];n=row['n'];ratio=row['min_ratio'];before=row['before'];trial=row['trial'];it=row['iterations']
   desc=notes[k] if k in notes else notes[k[:3] if g=='joint'else 'neck' if k.startswith('neck')else k.split('_',1)[1]]
   mode='采用新版'if row['adopt']else '保留原件'
   assert row['mesh_sha256']==sha(D/g/'print'/(k+'.stl'))
   assert row['final_sha256']==sha(P/'print'/(k+'.stl'))
  delta=0. if mode=='保留原件'else (before-trial)*n
  rs.append(dict(id=k,name=cn,group=groups[g],base='P6B' if b else 'P6F',mode=mode,n=n,old=before,trial=trial,chosen=before if mode=='保留原件'else trial,ratio=ratio,it=it,delta=delta,note=desc))
 assert len(rs)==27 and sum(y['n']for y in rs)==83
 return rs
def table(dest,rows):
 with dest.open('w',encoding='utf-8-sig',newline='')as f:csv.writer(f).writerows(rows)
if __name__=='__main__':
 rs=entries();save(D/'parts.json',rs)
 table(D/'逐件取舍.csv',[['文件名','零件','分组','件数','比较基准','原件净重 g','候选净重 g','最终单件 g','实装净减重 g（相对表内基准）','最低刚度保留 %','最终求解记录数','决定','旧孔与约束']] + [[x['id']+'.stl',x['name'],x['group'],x['n'],x['base'],*[round(x[a],4)for a in ('old','trial','chosen','delta')],round(100*x['ratio'],2) if x['ratio']else '见六件专项报告',x['it'],x['mode'],x['note']]for x in rs])
 for x in rs:
  x['img']=['data:image/jpeg;base64,'+base64.b64encode((D/'gallery'/(x['id']+str(i)+'.jpg')).read_bytes()).decode()for i in range(2)]
 (D/'index.html').write_text((D/'viewer.html').read_text().replace('__SAVE__',f"{sum(y['delta'] for y in rs if y['base']=='P6F'):.2f}").replace('/*ROWS*/[]',json.dumps(rs,ensure_ascii=False)))
