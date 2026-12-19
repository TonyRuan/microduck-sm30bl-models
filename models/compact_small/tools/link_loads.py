"""Stance port forces and moments, retaining both sole reactions and distal mass."""
from collections import defaultdict
import json
import numpy as np
from actions import OUT,read,model,patches,stats,planted
from gravity import subtree,G


def main():
    layout=read(OUT/'frame/placement.json');parts=read(OUT/'assembly/parts.json');j=layout['joints']
    active=read(OUT/'validation/actions.json')['actions'];ms=model(parts,layout,102.);feet=patches(parts)
    tip={}
    for key,link in layout['links'].items():
        # Head carriage also attaches directly to two shell halves. The indicated
        # branch cannot independently represent that closed load path.
        if key in ('head_carrier','head_yaw_roll','neck_front'):continue
        port=link['ports'][-1];name=port['joint'];below,child=subtree(ms,j,name)
        # Include the module's mating side, which is upstream of the revolute
        # joint but still downstream of the link/motor bolt interface.
        sub=[it for it in ms if it.body in child or it.name.startswith((name+'__',name+'_screws_'))]
        assert len(sub)>=len(below)
        tip[key]=(port,link['motion'],sub,child)
    results={key:[] for key in tip}
    seen=set()
    for label,record in active.items():
        for pose in record['records']:
            q=pose['q_deg'];uid=tuple(sorted(q.items()))
            if uid in seen:continue
            seen.add(uid);world=planted(j,q)
            contacts=stats(ms,j,world,feet)
            for key,(port,owner,sub,children) in tip.items():
                M=world[owner];center=(M@np.r_[port['center'],1])[:3]
                force=np.zeros(3);moment=np.zeros(3)
                for it in sub:
                    pos=(world[it.body]@np.r_[it.com_mm,1])[:3];f=np.array([0,0,-G*it.mass_g/1000])
                    force+=f;moment+=np.cross(pos-center,f)
                for i,s in enumerate(['left','right']):
                    if s+'_ankle' in children:
                        pos=np.r_[contacts['cop_mm'][i],0.];f=np.array([0,0,contacts['forces_N'][i]])
                        force+=f;moment+=np.cross(pos-center,f)
                results[key].append(dict(action=label,q_deg=q,neutral_coordinates_force_N=(M[:3,:3].T@force).round(4).tolist(),neutral_coordinates_moment_Nmm=(M[:3,:3].T@moment).round(4).tolist(),
                    f_N=round(float(np.linalg.norm(force)),4),m_Nm=round(float(np.linalg.norm(moment))*.001,4)))
    reduced={k:{'max_force':max(v,key=lambda r:r['f_N']),'max_moment':max(v,key=lambda r:r['m_Nm'])} for k,v in results.items()}
    doc=dict(scenarios='A2, nominal electronics, same supported trajectories as actions.json. World vertical gravity/ground, expressed in the link neutral-coordinate axes; no inertia or friction. Subtree + full mating motor hardware at the distal port. neck_rear rows give total for both parallel neck plates; distribution not resolved. Head carrier and shell closed paths excluded.',peaks=reduced,sampled=results)
    (OUT/'validation/端口静载.json').write_text(json.dumps(doc,ensure_ascii=False,indent=2)+'\n')
    for k,r in reduced.items():print(k,r['max_force']['f_N'],r['max_moment']['m_Nm'],flush=True)

if __name__=='__main__':main()
