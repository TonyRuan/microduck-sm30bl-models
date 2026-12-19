"""Replace only the necessary fixed parts. Recompute inertias, mounting points and standing feedforward."""
from base import *
import chinmod
def paths(d,x,b,boost=False):
    return D/'width'/('open' if boost==2 else 'boost' if boost else '')/f'd{d:g}_x{x:g}',D/'parts'/f'n{b:g}'
def meshfile(doc,name,p):
    doc.find(f'asset/mesh[@name="{name}"]').set('file',str(p.resolve()))
def build(label,d=0,x=0,b=0,off=0,n=0,h=0,k=0,lip=True,rail=False,boost=False):
    doc=ET.parse(base)
    for v in doc.findall('asset/mesh'):v.set('file',str((base.parent/v.get('file')).resolve()))
    out=D/'scene'/(label+'.xml')
    ws,ns=paths(d,x,b,boost);real={};extra={}
    if b:
        real.update(read(ns/'mass.json'))
        for name in ('neck_front','neck_rear','col_neck_front','col_neck_rear'):meshfile(doc,name,ns/(name+'.stl'))
    if d or x:
        import trimesh as tm
        for s in side:
            name=s+'_shin';raw=read(ws/(name+'.json'))
            dat=ws/'sliced.json'
            real[name]=dict(mass_g=(read(dat)[name] if dat.exists() else raw['mass_g']),com_mm=raw['com_cad_mm'],I_m2=raw['unit_inertia_m2'])
            meshfile(doc,name,ws/(name+'.stl'))
            proxy=D/'parts'/(('open' if boost==2 else 'boost' if boost else '')+ws.name+'_col_'+name+'.stl')
            tm.load(ws/(name+'.stl')).convex_hull.apply_translation(-anchors(s+'_knee_link')*1e3).export(proxy)
            meshfile(doc,'col_'+name,proxy)
    def move(z,v):z.set('pos',fmt(np.fromstring(z.get('pos','0 0 0'),sep=' ')+v))
    for key in ['left_ankle','right_ankle','head_pitch']:
        v=displaced(key+'/',d,x,b)
        move(doc.find(f'.//body[@name="{key}_link"]'),v)
        parent=doc.find(f'.//body[@name="{key}_link"]/..')
        for geom in parent.findall('geom'):
            a=geom.get('name','')
            if a.startswith('vis_'+key+'__')or a=='case_'+key:move(geom,v)
    for key,w,c,J in moving(d,x,b,real):
        t=doc.find(f'.//body[@name="{key}"]/inertial')
        t.set('pos',fmt(c));t.set('mass',str(w));t.set('fullinertia',fmt(J[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    if lip:extra['chin']=chinmod.apply(doc)
    if rail:
        sys.path.insert(0,str(F/'knee/sim'))
        from elastic import lump
        p=read(F/'support/rails/rail.json');t=doc.find('.//body[@name="torso"]')
        meshfile(doc,'trunk',F/'support/rails/trunk.stl')
        lump(t,[(.001*p['solid_delta_g'],np.array(p['com_mm'])*.001-[0,0,.18])])
        for j,ys in enumerate([8,-8]):ET.SubElement(t,'geom',{'class':'proxy','type':'cylinder','name':'col_rail_'+str(j),'pos':fmt(np.array([73,ys,-35])*.001),'size':'.009 .003','zaxis':'0 1 0'})
    for v in doc.findall('asset/mesh'):v.set('file',os.path.relpath(v.get('file'),out.parent))
    doc.getroot().set('model','Simple15_'+label)
    ET.indent(doc);doc.write(out,encoding='utf-8',xml_declaration=True)
    m=mj.MjModel.from_xml_path(str(out));data=mj.MjData(m)
    aligned_key(m,m.key_qpos[0],n,h,k)
    hold=trim(m,data,off)
    doc.find('.//key').set('qpos',fmt(m.key_qpos[0]));doc.find('.//key').set('ctrl',fmt(m.key_ctrl[0]))
    doc.write(out,encoding='utf-8',xml_declaration=True)
    assert np.all(abs(hold)<.980665) and m.nu==15 and np.all(m.key_ctrl[0]>=m.actuator_ctrlrange[:,0]) and np.all(m.key_ctrl[0]<=m.actuator_ctrlrange[:,1])
    res=dict(label=label,d=d,x=x,b=b,off=off,n=n,h=h,k=k,lip=lip,rail=rail,boost=boost,extra=extra,standing=hold,com_mm=data.subtree_com[1]*1000,kg=m.body_mass.sum(),mass=real)
    save(out.with_suffix('.json'),res)
    print(label,np.round([res['kg'],*hold[:7]],4),flush=True)
if __name__=='__main__':
    for g in sys.argv[1:]:
        label,*args=g.split(',')
        build(label,*map(int,args))
