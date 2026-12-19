"""Reconcile printed polymer, purchased hardware, and body tensors to independently compiled MJCF."""
from collections import defaultdict,Counter
import csv,hashlib,json,math
from variant import D,P,SOURCE,ET,np,mj,make,KINDS,masses
def read(path): return json.loads(path.read_text())
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def total_by_category(rows):
    out=defaultdict(float)
    for row in rows:
        key='printed' if row['sliced'] else row['key']
        out[key]+=row['mass_g']
    return dict(out)
def assemble(parts):
    w,p,unit=map(np.array,zip(*parts));c=np.average(p,weights=w,axis=0)
    I=sum(m*(T+np.eye(3)*(v@v)-np.outer(v,v)) for m,T,v in zip(w,unit,p-c))
    return w.sum(),c,I
def unit_tensor(g):
    shape=g.get('type');s=np.fromstring(g.get('size'),sep=' ')
    assert not any(k in g.attrib for k in ['fromto','euler','quat','axisangle','xyaxes'])
    if shape=='box':return np.diag(((s@s)-s*s)/3)
    if shape=='sphere':return np.eye(3)*(.4*s[0]**2)
    if shape=='capsule':
        r,h=s
        fc=(2*h)/(2*h+4*r/3)
        ix=fc*(h*h/3+r*r/4)+(1-fc)*(h*h+.75*h*r+.4*r*r)
        iz=(.5*fc+.4*(1-fc))*r*r
        return np.diag([ix,ix,iz])
    raise RuntimeError(shape)
def body_checks(m,parts):
    d=mj.MjData(m);mj.mj_forward(m,d);checks=[]
    for i in range(1,m.nbody):
        name=m.body(i).name
        mass,com,I=assemble(parts[name]);r=d.ximat[i].reshape(3,3)
        reference=r@np.diag(m.body_inertia[i])@r.T
        checks.append(dict(name=name,mass_g=mass*1000,error_mass_g=abs(mass-m.body_mass[i])*1e3,error_com_mm=np.linalg.norm(com-d.xipos[i])*1000,
                           tensor_rel_error=np.linalg.norm(I-reference)/np.linalg.norm(reference),min_eigenvalue_kg_m2=np.linalg.eigvalsh(I)[0]))
    return checks
def main():
    rows=read(P/'biped/mass_table.json')
    repeated=[]
    for key,count in (('left_hip_yaw',4),('left_hip_pitch',8)):
        repeated.extend([row for row in rows if row['name'].startswith(key+'__')]*count)
    result={}
    m=mj.MjModel.from_xml_path(str(P/'biped/scene.xml'))
    b=defaultdict(list)
    for row in rows:b[row['body']].append((row['mass_g']*.001,np.array(row['com_cad_mm'])*.001,np.array(row['unit_inertia_m2'])))
    checks=body_checks(m,b)
    result['biped']=dict(total_g=m.body_mass.sum()*1000,categories_g=total_by_category(rows),body_checks=checks,asset_sha256=digest(P/'biped/scene.xml'))
    assert len({r['name'] for r in rows})==len(rows)
    assert len([r for r in rows if r['key']=='REF_SM30BL_case'])==10
    assert sum(r['key']=='REF_SM30BL_case' for r in repeated)==12
    q=make()
    d=mj.MjData(q);mj.mj_forward(q,d)
    model=ET.parse(SOURCE).getroot()
    bodies=defaultdict(list)
    classifications=Counter()
    for body in model.findall('.//body'):
        name=body.get('name');ident=q.body(name).id
        assert np.allclose(d.xmat[ident],np.eye(3).ravel())
        for g in body.findall('geom'):
            if g.get('class')=='detail':
                assert float(g.get('mass','0'))==0
                assert float(model.find('.//default[@class="detail"]/geom').get('density'))==0
                continue
            kg=float(g.get('mass'));pos=np.fromstring(g.get('pos'),sep=' ')
            key='joints' if g.get('class')=='collision' else 'electronics' if g.get('name')=='electronics_allowance' else 'pads' if g.get('material')=='pad' else 'budget_body_and_links'
            classifications[key]+=kg*1000
            bodies[name].append((kg,pos+d.xpos[ident],unit_tensor(g)))
    qc=body_checks(q,bodies)
    assert abs(classifications['joints']-sum(x['mass_g'] for x in repeated))<1e-5
    result['quad']=dict(total_g=q.body_mass.sum()*1000,categories_g=dict(classifications),
                      joint_categories_g=total_by_category(repeated),body_checks=qc,asset_sha256=digest(SOURCE))
    for name,data in result.items():
        assert abs(sum(data['categories_g'].values())-data['total_g'])<1.e-5
        print(name,'g',data['total_g'],data['categories_g'])
        audit=data['body_checks']
        print('max errors g,mm,tensor relative',*(max(r[x] for r in audit) for x in ['error_mass_g','error_com_mm','tensor_rel_error']))
        assert all(r['error_mass_g']<1e-5 and r['error_com_mm']<1e-6 and r['tensor_rel_error']<.0001 and r['min_eigenvalue_kg_m2']>0 for r in audit)
    f=read(D/'fixtures.json')
    report=[]
    for key,row in f.items():
        if key=='foot_pad':continue
        report.append([key,row['qty'],row['mass_per_g'],row['solid_vol_cm3']*1.27]+[masses(k)[key] for k in ['lean','mix','base','stress']])
    with (D/'proxy_masses.csv').open('w',encoding='utf-8-sig',newline='') as file:
        writer=csv.writer(file)
        writer.writerow(['等效体','数量','原参考单重g','PETG实心单重g','3墙15%单重g','4墙20%单重g','5墙33.3%单重g','压力测试单重g'])
        writer.writerows(report)
    for tag in ('base','mix','lean'):
        summary=read(D/f'{tag}_slices.json')
        for rec in summary['parts']:
            assert digest(D/'fixtures'/(rec['name']+'.stl'))==rec['sha256']
            assert not rec['supports_enabled']
            assert abs(sum(rec['lengths'].values())*np.pi*(1.75/2)**2*1.27/1000-rec['mass'])<1.e-6
    scenarios={}
    joint_file=D.parent/'slice/joint_g.json'
    variants=read(joint_file) if joint_file.exists() else {'baseline':{}}
    for k in KINDS:
        mm=make(k,recalibrate=True);dd=mj.MjData(mm)
        mj.mj_resetDataKeyframe(mm,dd,mm.key('stand').id);mj.mj_forward(mm,dd)
        g=mm.body_mass.sum()*1000
        mass1=sum(masses(k)[s]*row['qty'] for s,row in f.items() if s!='foot_pad')
        assert abs(g-(mass1+classifications['electronics']+classifications['pads']+classifications['joints']))<1e-6
        scenarios[k]=dict(frame_g=mass1,total_g=g,stand_com_mm=(dd.subtree_com[1]*1000).tolist(),
                         body_mass_g={mm.body(i).name:x*1000 for i,x in enumerate(mm.body_mass) if i},
                         total_g_with_joint_options={n:make(k,joint_g=v).body_mass.sum()*1000 for n,v in variants.items()})
    result['quad']['mass_scenarios']=scenarios
    (D/'audit.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':main()
