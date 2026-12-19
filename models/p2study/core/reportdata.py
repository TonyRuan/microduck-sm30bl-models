from package import *
import trimesh as tm
def ref():
 rows=list(csv.reader((P/'打印件清单.csv').open(encoding='utf-8-sig')))
 out=[rows[0][:2]+['用途']+rows[0][3:12]+[rows[0][-1]]]
 for row in rows[1:]:
  src=P/row[0];k=src.stem;dest=K/row[0];label='P1 通用件'
  if row[0].startswith('gauges/'):label='核对舵机和紧固件'
  if (A/src.name).is_file():
   dest=A/src.name;label='P2 替换件';v=tm.load(dest)
   assert row[1]=='1'
   row[3:6]=['%.3f'%x for x in v.extents];w=read(H/(k+'_slice.json'))['mass'];row[10:12]=[round(w,3)]*2;row[-1]=sha(dest)
  else:
   assert sha(src)==row[-1],k
   cp(src,dest)
  out.append([str(dest.relative_to(K)),row[1],label]+row[3:12]+[row[-1]])
 table(K/'打印件清单.csv',out)
 assert sum(int(s[1])for s in out[1:] if not s[0].startswith('gauges/'))==83
 cp(P/'plates/00_fit.3mf',K/'gauges/00_fit.3mf')
 for n in ['预装螺母','舵机标定记录','五金清单','合拢检查']:cp(P/('guide/'+n+'.csv'),H/(n+'.csv'))
 order=list(csv.reader((P/'guide/装配顺序.csv').open(encoding='utf-8-sig')))
 order=[a[:-1]for a in order]
 for row in order:
  if row[0]=='23':row[6]='第 3、4 孔侧向喂入。第 4 孔按本目录膝部侧向送钉.csv 的新方向'
 table(H/'装配顺序.csv',order)
 print(len(order),sum(float(r[11])for r in out[1:]if not r[0].startswith('gauges/')))
def data():
 rows=[['构型','参数','结束原因','秒','前进 m','横移 m','交替次数','最重轴 RMS Nm','最高单轴 P99 请求 Nm','全机限幅 %','双踝限幅 %','冲量加权滑速 mm/s','质量 kg']]
 def append(k,label,v):
  rows.append([k,label,v['stop']]+[round(v[u],5)for u in ['sec','dx','dy','alternations','rms','p99','sat']]+[round(v['ak']['sat'],5),round(v['fs'],5),round(v['mass'],5)])
 for file,names,p,label in [('primary',{'balance':'P1','flat':'低平脚'},'tuned','P1'),('shape',{'f6':'低平脚向内偏 6','m0':'浅跟低脚','m10':'浅跟低脚向内偏 10'},'tuned','P1'),('legs',{'a6':'低平脚与整踝内收 6','a10':'低平脚与整踝内收 10','b10':'P2'},'tuned','P1'),('choice',{'balance':'P1','flat':'低平脚','m0':'浅跟低脚','a10':'低平脚与整踝内收 10','m10':'浅跟低脚向内偏 10','b10':'P2'},'g90','P2')]:
  for v in read(D/(file+'.json')):
   if v['profile']==p and v['case'] in names and v['lag']==0 and v['ratio']==1 and v['tc']==2:append(names[v['case']],label,v)
 table(E/'交叉对照.csv',rows);rows=rows[:1]
 s=read(D/'fair_tests.json')
 for v in s:
  v['case']='p1' if v['case']=='balance'else 'balance'
  name=v['profile'];cp(D/(name+'.json'),V/'paired'/(name+'.json'));v['profile']='paired/'+name
  append('P1' if v['case']=='p1'else 'P2',name,v)
 save(E/'paired.json',s);table(E/'等预算复试.csv',rows)
 for nm in ['screen','second']:cp(D/(nm+'.csv'),E/'trials'/(nm+'.csv'))
 save(E/'run80_long.json',json.loads(Path('/tmp/p2rpm60.log').read_text().split('\n',1)[1]))
 for src,name in [('margin','降额'),('sweep','干扰'),('cadence','周期')]:
  raw=read(E/(src+'.json'));cols=['case','period_s','tag','mu','tc','g','vy','ratio','lag','seed','sec','stop','alternations','dx','dy','rms','p99','peak','requested_peak','sat','fs','lift']
  table(E/(name+'.csv'),[['模型','周期 s','分组','摩擦','足底时间常数 ms','额外质量 g','初始侧速 m/s','力矩上限比例','延迟 ms，负数为抖动上界','种子','时长 s','停止原因','交替次数','前进 m','横移 m','最重轴 RMS Nm','最大单轴 P99 请求 Nm','实际峰值 Nm','请求峰值 Nm','全机限幅 %','冲量加权滑速 mm/s','抬脚中位 mm']]+[[a.get(k,.34 if k=='period_s'else '')for k in cols]for a in raw])
 f=K/'impact/README.md';t=f.read_text().split('JSON 的 xml 与 profile')[0]
 f.write_text(t+'JSON 记录包内两个场景和步态参数的 SHA256，已按包内相对路径重跑。\n')
 cp(D/'watch.py',V/'video.py')
if __name__=='__main__':ref();data()
