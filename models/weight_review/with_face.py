"""Rebuild inertias and the visible front panel, keeping the original head collision proxy."""
from evaluate import *
import shutil
PANEL=D/'face'
panel=read(PANEL/'check.json'); paths=read(PANEL/'grid25.json')
assert paths['sha256']==panel['sha256']==audit.digest(PANEL/'face_one.stl')
remove={'eye_ring','camera_blank','lamp_blank'}
def custom(pref,key,policy):
    weights={n:m for n,m in variants[pref].items() if n not in remove}
    weights['face']=paths['mass']
    assert len(weights)==27
    with tempfile.TemporaryDirectory() as tmp:
        local=Path(tmp);catalog=local/'input'
        src=calibrate.SRC
        shutil.copytree(src,catalog)
        table=[r for r in read(src/'mass_table.json') if r['key'] not in remove]
        item=next(r for r in table if r['key']=='face')
        item.update(com_cad_mm=panel['com_cad_mm'],unit_inertia_m2=panel['unit_inertia_m2'],mass_g=paths['mass'])
        write(catalog/'mass_table.json',table)
        robot=ET.parse(catalog/'robot.xml')
        asset=robot.find('asset')
        parent=robot.find('.//body[@name="head_roll_link"]')
        for k in remove:
            asset.remove(asset.find('mesh[@name="'+k+'"]'))
            parent.remove(parent.find('geom[@name="vis_'+k+'"]'))
        geom=parent.find('geom[@name="vis_face"]')
        old=np.fromstring(geom.get('pos'),sep=' ')
        offset=panel['bed_offset']
        geom.set('quat','.5 .5 .5 .5')
        geom.set('pos',calibrate.fmt(old+np.array([130,offset[0],offset[1]])*.001))
        asset.find('mesh[@name="face"]').set('file','face_one.stl')
        shutil.copyfile(PANEL/'face_one.stl',catalog/'assets/face_one.stl')
        robot.write(catalog/'robot.xml')
        folder=local/'calibrated'
        calibrate.SRC=catalog
        try:m=calibrate.generate(folder,weights)
        finally:calibrate.SRC=src
        filename=export_scene(folder,key)
        scene=ET.parse(filename)
        old_path=scene.find('compiler').attrib.pop('meshdir')
        for mesh in scene.findall('asset/mesh'):
            name=mesh.get('file')
            mesh.set('file', '../face/face_one.stl' if name=='face_one.stl' else old_path+'/'+name)
        scene.write(filename,encoding='utf-8',xml_declaration=True)
        m2=mj.MjModel.from_xml_path(str(filename))
        assert m2.npair==1606 and m.ngeom==m2.ngeom
        assert abs(m2.body_mass.sum()*1000-summary['nonprint_g']-total(weights))<1e-5
        for attr in ['body_mass','body_inertia','key_ctrl','geom_pos']:
            np.testing.assert_allclose(getattr(m,attr),getattr(m2,attr),atol=1e-12)
        # Verify optical plate's actual world coordinates after MuJoCo's internal mesh centering.
        raw=mj.MjData(m2);mj.mj_forward(m2,raw)
        g=m2.geom('vis_face').id
        pos=raw.geom_xpos[g]*1000
        cfg=read(folder/'parameters.json')
        pos+=np.array(cfg['neutral_root_cad_mm'])-m2.qpos0[:3]*1000
        mid=m2.geom_dataid[g]
        a=m2.mesh_vertadr[mid];b=m2.mesh_faceadr[mid]
        pts=m2.mesh_vert[a:a+m2.mesh_vertnum[mid]]@raw.geom_xmat[g].reshape(3,3).T*1e3+pos
        cells=pts[m2.mesh_face[b:b+m2.mesh_facenum[mid]]]
        volume=np.einsum('ij,ij->i',cells[:,0],np.cross(cells[:,1],cells[:,2]))/6
        center=np.average(cells.sum(1)/4,weights=volume,axis=0)
        np.testing.assert_allclose(center,panel['com_cad_mm'],atol=.001)
        np.testing.assert_allclose(np.ptp(pts,axis=0)[[1,2,0]],panel['dimensions_mm'],atol=.001)
        hold=(m.key_ctrl[0]-m.key_qpos[0,m.jnt_qposadr[m.actuator_trnid[:,0]]])*m.actuator_gainprm[:,0]
        results=[]
        for r in (1.,.95,.9):
            env=Walker(filename,r)
            a=audit.measure(env,policy,True,r)
            env.close()
            a.update(profile=key,source_without_face=pref,hold_Nm=dict(zip(cfg['joint_order'],hold.tolist())),com_m=cfg['keyframe']['expected_com_world_m'],print_g=total(weights),scene_sha256=audit.digest(filename))
            print(key,r,a['trial_50Hz']['seconds'],a['trial_50Hz']['displacement_m'],flush=True)
            results.append(a)
        return results,weights
if __name__=='__main__':
    audit.torch.set_num_threads(1)
    policy=audit.PPO.load(audit.POLICY,device='cpu')
    saved=read(OUT/'walk.json')
    assert saved['policy_sha256']==audit.digest(audit.POLICY)
    results=[r for r in saved['tests'] if r['profile'] in variants]
    assert len(results)==18
    w={}
    for pref,tag in [('baseline','one_face'),('shell_only','one_face_head'),('hips_unchanged','one_face_keep_hips')]:
        trial,w[tag]=custom(pref,tag,policy);results+=trial
    write(OUT/'one_face_grams.json',w)
    save_results(results)
