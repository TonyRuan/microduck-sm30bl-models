"""Joint loads under vertical support at the stand keyframe, with no internal pretension."""
from pathlib import Path
import numpy as np
import mujoco as mj
import hashlib, json
D=Path(__file__).resolve().parent
paths={'official_mjcf': 'sources/microduck/scene_allcollisions.xml',
       'fit42':'fit_42/training/model/scene.xml',
       'light':'platform_compare/biped/scene.xml'}
def examine(k,filename):
    path=D.parent/filename
    m=mj.MjModel.from_xml_path(str(path))
    d=mj.MjData(m)
    key='STAND' if k=='official_mjcf' else 'stand'
    mj.mj_resetDataKeyframe(m,d,m.key(key).id)
    m.opt.gravity[2]=-9.80665
    mj.mj_forward(m,d)
    mass=m.body_mass.sum()
    com=d.subtree_com[1]
    sides=['left','right']
    sy=[d.site(s+('_foot' if k=='official_mjcf' else '_sole')).xpos[1] for s in sides]
    frac=(com[1]-sy[1])/(sy[0]-sy[1])
    applied=np.zeros(m.nv)
    legs=[]
    for s,w,y in zip(sides,[frac,1-frac],sy):
        assert 0<w<1
        hip,knee,ankle=[m.joint(s+'_'+n).id for n in ('hip_pitch','knee','ankle')]
        pt=np.array([com[0],y,0.])
        force=np.array([0.,0.,-w*mass*m.opt.gravity[2]])
        mj.mj_applyFT(m,d,force,np.zeros(3),pt,m.jnt_bodyid[ankle],applied)
        a=d.xaxis[knee]
        geom=lambda j:np.linalg.norm(np.cross(d.xanchor[j]-d.xanchor[knee],a))
        j=m.jnt_dofadr[knee]
        arm=np.cross(pt-d.xanchor[knee],force)@a/force[2]
        moment=d.qfrc_bias[j]-force[2]*arm
        assert np.isclose(moment,d.qfrc_bias[j]-applied[j])
        legs.append(dict(side=s,thigh_mm=1000*geom(hip),shank_mm=1000*geom(ankle),
            support_N=force[2],projected_arm_mm=1000*abs(arm),leg_gravity_Nm=abs(d.qfrc_bias[j]),
            knee_abs_Nm=abs(moment)))
    residual=d.qfrc_bias-applied
    assert np.max(np.abs(residual[:6]))<1.e-10
    return dict(scene=filename,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),mass_kg=mass,
                com_mm=(1000*com).tolist(),legs=legs,avg_knee_Nm=np.mean([p['knee_abs_Nm'] for p in legs]),
                static_balance_max_abs=np.max(abs(residual[:6])),
                torque_Nm={m.joint(i).name: residual[m.jnt_dofadr[i]] for i in range(1,m.njnt)})
if __name__=='__main__':
    result={k:examine(k,p) for k,p in paths.items()}
    ref=result['official_mjcf']
    for k,x in result.items():
        length=lambda r: r['legs'][0]['thigh_mm']+r['legs'][0]['shank_mm']
        x['relative_mass_times_length']=x['mass_kg']*length(x)/(ref['mass_kg']*length(ref))
        x['relative_static_knee']=x['avg_knee_Nm']/ref['avg_knee_Nm']
        print(k,x['mass_kg'],x['avg_knee_Nm'],x['relative_mass_times_length'],x['relative_static_knee'])
    (D/'stance.json').write_text(json.dumps(result,indent=2)+'\n')
