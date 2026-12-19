"""Panel/tray fastener envelopes, revised ankle path, and a human-facing route summary."""
import csv
import json
import numpy as np
from penetration import BooleanStation
from open_heads import HERE,pin,read
from join import gather
from bolt_access import ports,OUT

def inspect(station,shape):
    box=shape.bounding_box()
    ids=np.where(np.min(np.minimum(station.high,box[3:])-np.maximum(station.low,box[:3]),axis=1)>.0001)[0]
    hits={}
    for i in ids:
        if station.names[i].endswith('_port_heads'):continue
        v=(shape^station.body(i)).volume()
        if v>.0001:hits[station.names[i]]=round(v,6)
    return hits

def covers(st):
    data=read(OUT/'tray/tray.json')
    layout=read(OUT/'frame/placement.json')
    shift=np.array(layout['official_trunk_shift_before_scaling'])
    rows=[]
    for side in (1,-1):
        for z in (124.5,139.):
            p=(np.array([81.25,side*31,z])+shift)*layout['scale']
            n=np.array([1.,0.,0.])
            shape=pin(1.5,p,n,-4.64,3.36)+pin(2.85,p,n,3.366,5.016)
            rows.append(dict(name='face',center=p.tolist(),contacts_mm3=inspect(st,shape),head_entry_mm3=inspect(st,pin(2.85,p,n,5.016,120))))
        for x,z in data['holes_XZ_mm']:
            p=np.array([x,side*data['tab_mating_plane_abs_y_mm'],z])
            n=np.array([0.,side,0.])
            shape=pin(1.5,p,n,-8.,6.)+pin(2.85,p,n,6.,7.65)+pin(3.18,p,n,-5.9,-3.5)
            rows.append(dict(name='rear_tray',center=p.tolist(),contacts_mm3=inspect(st,shape),head_entry_mm3=inspect(st,pin(2.85,p,n,7.65,120))))
    return rows

def ankles(st,trials):
    cases=[]
    for trial in trials:
        seq=trial['seq']
        if seq not in [13,22,20,29]:continue
        step=np.array([.01,0.,1.]) if seq in [13,22] else np.array([0.,0.,-1.])
        by_pair={}
        A=gather(st,trial['moving']);B=gather(st,trial['fixed'])
        # Check even very small positive contacts, not only those above .01 mm3.
        for z in np.r_[0.,np.arange(.1,10.01,.1),np.arange(10.5,60.01,.5),np.arange(61,121)]:
            delta=step*z
            possible=np.all(np.minimum(st.high[A,None,:]+delta,st.high[B])-np.maximum(st.low[A,None,:]+delta,st.low[B])>.0001,axis=2)
            for i,j in zip(*np.where(possible)):
                a,b=A[i],B[j]
                obj=st.body(a).translate(delta.tolist())^st.body(b)
                v=obj.volume()
                key=st.names[a]+' → '+st.names[b]
                if v>max(1e-7,by_pair.get(key,{}).get('volume_mm3',0)):
                    by_pair[key]=dict(z_mm=round(float(z),2),volume_mm3=v,bounds_mm=list(obj.bounding_box()))
        cases.append(dict(seq=seq,delta_per_z_mm=step.tolist(),peak_contacts=by_pair))
        print(seq,by_pair,flush=True)
    return cases

def compile_table(routes,ankle):
    axial=read(HERE/'axial_overlap.json')
    with (HERE.parent/'合拢检查.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['序号','关节','接收件','零位刚体合拢检查','接收件从装好位置退出方向 XYZ','碰撞示例','轴向退出量 mm','单对交叠 mm³'])
        for entry in read(HERE/'order.json'):
            i=entry['seq'];row=next((k for k in routes if k['seq']==i),None)
            label='同一组件补锁螺钉';direction='';pair='';step='';volume=''
            if row:
                if row['route']:
                    label='找到抽样路径'
                    direction=' '.join(str(round(k,4)) for k in row['route'])
                elif i in (20,29):
                    label='驱动板擦边，首件去毛刺复核'
                    direction='0 0 -1'
                    key,r=next(iter(next(k for k in ankle if k['seq']==i)['peak_contacts'].items()))
                    pair=key;step=r['z_mm'];volume=round(r['volume_mm3'],7)
                else:
                    label='未找到直接平移路径'
                    q=next((r for r in axial if r['seq']==i and r['step_mm']>0),None)
                    if q:
                        r=q['hits'][0];pair=r['a']+' → '+r['b'];step=q['step_mm'];volume=r['mm3']
            writer.writerow([i,entry['joint'],entry['receiver'],label,direction,pair,step,volume])

if __name__=='__main__':
    st=BooleanStation();trials=read(HERE/'routes.json')
    covers_result=covers(st)
    print(covers_result,flush=True)
    head_hits=[]
    for name,p in ports():
        n=np.array(p['normal'])
        for k,h in enumerate(p['holes']):
            hit=inspect(st,pin(2.85,np.array(h),n,3.505,5.15))
            if hit:head_hits.append(dict(name=name,joint=p['joint'],hole=k+1,common_mm3=hit))
    print('nominal head overlaps',head_hits,flush=True)
    checks=ankles(st,trials)
    compile_table(trials,checks)
    (HERE/'assembly_test.json').write_text(json.dumps(dict(fittings=covers_result,nominal_port_head_hits=head_hits,ankles=checks),indent=2)+'\n')
