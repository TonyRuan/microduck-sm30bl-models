"""Test final-stage accessory withdrawal and insertion with all preceding items fixed."""
from scan import *
from bolt_access import component
import fcl

ACCESSORIES=['skin/face','skin/eye_ring','skin/camera_blank','skin/lamp_blank','rear_tray']
def direction_x(name):
    return np.array([-1.,0.,0.]) if name=='rear_tray' else np.array([1.,0.,0.])

def search(st,A,B,v,pitch=.2,length=180.):
    A=np.asarray(A);B=np.asarray(B)
    bounds=(st.low[A].min(axis=0),st.high[A].max(axis=0))
    steps=np.r_[0.,.005,.02,.05,np.arange(.1,length,pitch),length]
    records={};tried=[]
    for b in B:
        for a in A:
            delta=steps[:,None]*v
            sel=steps[np.all(np.minimum(st.high[a]+delta,st.high[b])-np.maximum(st.low[a]+delta,st.low[b])>.000002,axis=1)]
            if not len(sel):continue
            key=st.names[a]+' → '+st.names[b];tried.append(key)
            obj=st.solids[a];hit=[]
            for t in sel:
                obj.setTranslation(v*t)
                if fcl.collide(obj,st.solids[b],fcl.CollisionRequest(),fcl.CollisionResult()):hit.append(float(t))
            obj.setTranslation(np.zeros(3))
            if not hit:continue
            samples=[]
            for j in np.unique(np.linspace(0,len(hit)-1,min(9,len(hit))).astype(int)):
                k=hit[j]
                penetration=st.body(a).translate(v*k)^st.body(b)
                samples.append(dict(step=k,vol_mm3=float(penetration.volume()),bbox_mm=list(penetration.bounding_box()) if penetration.volume()>1e-10 else None))
            records[key]=dict(n=len(hit),enter=hit[0],exit=hit[-1],peak_sample_mm3=max(s['vol_mm3'] for s in samples),samples=samples)
    return dict(moving=[st.names[k] for k in A],direction=v.tolist(),travel=float(length),step_mm=float(pitch),checked=tried,contacts=records)

def test(st,group,v,omit=(),**kwargs):
    A=[i for i,key in enumerate(st.names) if key in group]
    B=[i for i,key in enumerate(st.names) if key not in group and key not in omit]
    return search(st,A,B,v,**kwargs)

def show(q):
    print(q['moving'],q['direction'],[(k,round(r['enter'],3),round(r['exit'],3),round(r['peak_sample_mm3'],6)) for k,r in q['contacts'].items()],flush=True)

if __name__=='__main__':
 st=BooleanStation();answers=[]
 for key in ACCESSORIES:
    i=st.names.index(key)
    print(key,np.round(st.low[i],3),np.round(st.high[i],3),flush=True)
    q=test(st,[key],direction_x(key))
    show(q);answers.append(q)
 (HERE/'access_trial.json').write_text(json.dumps(answers,indent=2)+'\n')
