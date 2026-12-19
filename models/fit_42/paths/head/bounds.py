"""Supplement sampled paths with conservative FCL distance bounds for rigid translation.

Parametrize a rigid straight line by length s. Pair separation is 1-Lipschitz.
A midpoint separation exceeding the half-span bounds the entire interval.
Uses mm, double precision FCL and CAD triangles, not a tolerance stack-up.
"""
from tools_head import *

EPS=.00002
START=.005
def assess(st,rec):
    installed=rec['already_assembled_heads']
    def ids(keys):
        return list(gather(st,keys))+[st.names.index(k) for k in installed if k.split('/')[0] in keys]
    D=np.asarray(rec['d']);D=D/np.linalg.norm(D)
    finish=rec['distance']+1
    a_list=ids(rec['moving']);b_list=ids(rec['fixed'])
    unresolved=[];critical=[];observed=[];rests=[]
    calls=0;pairs_tested=0;certified=0
    for a in a_list:
      for b in b_list:
        olo=st.low[b]-st.high[a];ohi=st.high[b]-st.low[a]
        low,high=START,finish
        # Keep 0.5 mm outside AABB overlap to record useful clearances.
        for index,component in enumerate(D):
            lo=olo[index]-.5;hi=ohi[index]+.5
            if abs(component)<1.e-12:
                if lo>0 or hi<0:high=-1.
            else:
                x,y=sorted((lo/component,hi/component))
                low=max(low,x);high=min(high,y)
        if low>=high:continue
        pairs_tested+=1
        obj=st.solids[a];other=st.solids[b]
        av,bv=st.names[a],st.names[b]
        if np.max(olo)<.001 and np.min(ohi)>-.001:
            if fcl.collide(obj,other,fcl.CollisionRequest(),fcl.CollisionResult()):
                overlap=(st.body(a)^st.body(b)).volume()
                rests.append([av,bv,overlap])
        intervals=[(low,high)]
        observed_min=(1000.,0.)
        while intervals:
            u,v=intervals.pop()
            t=.5*(u+v)
            obj.setTranslation(D*t)
            value=fcl.distance(obj,other,fcl.DistanceRequest(),fcl.DistanceResult());calls+=1
            observed_min=min(observed_min,(float(value),float(t)))
            if value>.5*(v-u)+EPS:
                certified+=1;continue
            if value<=0 or v-u<1.e-5:
                unresolved.append((av,bv,float(u),float(v),float(value)));break
            intervals.extend([(u,t),(t,v)])
        obj.setTranslation(np.zeros(3))
        if observed_min[0]<.5:observed.append(dict(a=av,b=bv,min_seen_mm=observed_min[0],at_mm=observed_min[1]))
    record=dict(seq=rec['seq'],start_mm=START,end_mm=finish,filtered_pairs=pairs_tested,
                 distance_calls=calls,bounded_intervals=certified,unresolved=unresolved,
                 neutral_intersections_mm3=rests,observations=observed)
    print(rec['seq'],calls,certified,unresolved,rests,flush=True)
    return record
if __name__=='__main__':
 st=BooleanStation()
 results=[assess(st,r) for r in read(HERE/'validated_paths.json') if 'd' in r]
 (HERE/'intervals.json').write_text(json.dumps(results,indent=2)+'\n')
