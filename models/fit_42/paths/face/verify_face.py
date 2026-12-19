"""Verify front insertion after the shells, with four M3 service screws and the bezels."""
from tools_face import *
from assembly_checks import inspect as overlap
def check(st):
    vec=np.array([1.,0,0])
    bolts=[]
    for h in centers():
        hardware=pin(1.5,h,vec,-4.64,3.36)+pin(2.85,h,vec,3.366,5.016)
        bolts.append(dict(point=h.tolist(),contacts=overlap(st,hardware),entry=overlap(st,pin(2.85,h,vec,5.016,125.))))
        assert not bolts[-1]['contacts'] and not bolts[-1]['entry']
    allrows=[]
    for j,key in enumerate(facings):
        a=st.names.index(key)
        obj=st.solids[a];raw=st.body(a)
        per_row=[]
        allowed=facings[j:]
        for b,k in enumerate(st.names):
            if k in allowed:continue
            if np.any(st.low[a]>st.high[b]+.5) or np.any(st.low[b,1:]>st.high[a,1:]+.5):continue
            other=st.solids[b];travel=float(st.high[b,0]-st.low[a,0]+1)
            if travel<=.005:continue
            v0=(raw^st.body(b)).volume()
            assert v0<.0001,(key,k,v0)
            start=float(fcl.distance(obj,other,fcl.DistanceRequest(),fcl.DistanceResult()))
            # Hold each previously installed part still. Bound minimum separation
            # on each subinterval by midpoint distance minus half the translation.
            stack=[(.005,travel)]
            count=0;max_contact=0.;near=1e6;time=0.
            while stack:
                u,v=stack.pop();count+=1
                mid=(u+v)/2
                obj.setTranslation(vec*mid)
                sep=float(fcl.distance(obj,other,fcl.DistanceRequest(),fcl.DistanceResult()))
                if sep<near:near=sep;time=mid
                if sep>(v-u)/2+.00002:continue
                if v-u<.00001 or sep<=0:raise RuntimeError((key,k,mid,sep))
                stack.extend([(u,mid),(mid,v)])
            obj.setTranslation(np.zeros(3))
            per_row.append(dict(obstacle=k,rest_common_mm3=v0,rest_surface_distance_mm=start,
                                smallest_sample_mm=near,at_mm=time,tests=count,checked_start_mm=.005,checked_end_mm=travel))
        print(key,[(r['obstacle'],round(r['rest_surface_distance_mm'],5),r['tests']) for r in per_row],flush=True)
        allrows.append(dict(moving=key,exit=[1.,0.,0.],checks=per_row))
    (HOME/'verified.json').write_text(json.dumps(dict(bolts=bolts,motions=allrows),indent=2)+'\n')
if __name__=='__main__':check(BooleanStation())
