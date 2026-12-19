"""High-resolution single-hinge test of actual clearances including insertion supports."""
from motion import *
from scipy.spatial.transform import Rotation
st=Bench()
layout=read(ROOT/'compact_small/outputs/frame/placement.json')['joints']
def check(key,group,target,a,b):
    A=np.array([i for i,c in enumerate(st.parts) if c['motion'] in group])
    B=np.array([i for i,n in enumerate(st.names) if n in target]) if target else np.array([i for i in range(len(st.parts)) if i not in A])
    j=layout[key]
    hits={}
    for deg in np.arange(a,b+.01,.1):
        r,t=about(j['axis'],j['center'],deg)
        for x,y,v,box in st.probe(A,B,r,t):
            label=st.names[x]+' / '+st.names[y]
            if v>hits.get(label,{}).get('volume',1.e-7):hits[label]=dict(volume=v,angle=deg,box=box)
    print(key,len(hits),[(k,round(v['volume'],5),round(v['angle'],2),np.round(v['box'],2).tolist()) for k,v in hits.items()][:10],flush=True)
    return hits
if __name__=='__main__':
 result={}
 for side,sgn in [('left',1),('right',-1)]:
    names=[side+'_'+k for k in ['hip_yaw','hip_roll','hip_pitch','knee','ankle']]
    result[names[0]]=check(names[0],names,['trunk','skin/body_'+side[0].upper(),'rear_tray'],-22 if sgn==1 else -20,20 if sgn==1 else 22)
    result[names[2]]=check(names[2],names[2:],[side+'_roll_pitch'],-54 if sgn==1 else -86,86 if sgn==1 else 54)
 result['mouth']=check('mouth',['mouth'],None,0,20)
 (HERE/'extremes.json').write_text(json.dumps(result,indent=2)+'\n')
