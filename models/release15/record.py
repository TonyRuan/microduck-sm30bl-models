from common import *
import numpy as np
a=read(E/'balance_tuned.json');q=read(E/'loadcases.json')
labels='左髋偏航 左髋横滚 左髋俯仰 左膝 左踝 颈根俯仰 头部俯仰 头部偏航 头部横滚 下喙 右髋偏航 右髋横滚 右髋俯仰 右膝 右踝'.split()
b=read(S/'bounds.json')
t=[['仿真动作序号（从1起）','名称','关节','仿真站姿角 °','仿真预备姿态角 °','行走测试下界 °','行走测试上界 °','实物总线ID','原始零位读数','正方向','实测无干涉范围','插头及线束','备注']]
g=[['名称','关节','20 s RMS N·m','20 s 限幅占比 %','20 s 输出峰值 N·m','限幅前绝对请求P99 N·m','仿真峰值角速率 rad/s','最小角 °','最大角 °']]
for i,(k,r) in enumerate(a['axes'].items()):
 assert k==list(b)[i]
 t.append([i+1,k,labels[i],round(q['balance']['angles'][i],2),round(q['ready']['angles'][i],2),*b[k]]+['']*6)
 g.append([k,labels[i]]+[round(x,5)for x in [r['rms'],r['sat'],r['peak'],r['p99'],r['speed'],*r['angles_deg']]])
csvfile(K/'guide/舵机标定记录.csv',t)
csvfile(E/'步行逐轴.csv',g)
t=[['零件或物料','件数','预计合计 g','实称合计 g','备注']]
parts=read(E/'mass.json')
extra={'REF_SM30BL_case':'15 颗舵机，金属盘、线束分开记录','REF_SM30BL_horn':'金属圆盘','REF_MR105ZZ':'轴承','REF_5x3p2x8_sleeve':'金属隔套','fasteners':'所有螺钉、螺母、嵌件及垫片','cargo':'实际电池、电控、固定物等','wires':'舵机线束'}
for k in [*num,*extra]:
 x=[v for v in parts if v['key']==k]
 assert x
 t.append([k,'整套'if k in ('wires','cargo','fasteners')else len(x),round(sum(p['mass_g']for p in x),3),'',extra.get(k,'清掉支撑后称重')])
assert abs(sum(z[2]for z in t[1:])-a['mass']*1e3)<.02
csvfile(K/'guide/实称记录.csv',t+[['合计','1 台',round(a['mass']*1e3,3),'','整机含电池复称，量规不装机']])
print('relative mass',len(parts),q['balance']['hip_knee_mm'],q['balance']['neck_arm_mm'])
