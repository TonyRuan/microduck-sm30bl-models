"""Paired pose screen of all yaw and roll node components vs the trunk.
Both runs use the same samples. This checks two adjacent chains, not free body motion."""
from horncheck import *
sys.path.insert(0,str(K/'geom'))
from cadcheck import Guard
def scan():
    G=D.parent/'P6G_Sim/P6'
    old=Guard(K/'simulation/seat.xml',exact=True);new=Guard(G/'simulation/seat.xml',exact=True)
    assert old.names==new.names and np.array_equal(old.node,new.node)
    out={}
    for side,basej in [('left',0),('right',10)]:
        axes,c,lim=params(side)
        for off in [1,2]:
            ix=np.where(old.node==basej+off)[0];keep={i:dict(name=old.names[i],P6F=[],P6G=[])for i in ix}
            angles=np.linspace(*lim[0],int(round(np.ptp(lim[0])*(10 if off==1 else 2)))+1)
            rolls=[0.] if off==1 else np.linspace(*lim[1],int(round(np.ptp(lim[1])*2))+1)
            pairs=np.array(np.meshgrid(angles,rolls)).reshape(2,-1).T
            A,B=[Rotation.from_rotvec(n*np.radians(x[:,None])).as_matrix()for n,x in zip(axes,pairs.T)]
            R=A@B;t=c[0]+A@(c[1]-c[0])-R@c[1]
            for key,g in [('P6F',old),('P6G',new)]:
                obj=g.objects[g.names.index('trunk')]
                req=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
                for i in ix:
                    j=g.objects[i]
                    for row,(mat,d) in enumerate(zip(R,t)):
                        j.setTransform(fcl.Transform(mat,d))
                        if fcl.collide(obj,j,req,fcl.CollisionResult()):keep[i][key].append(row)
            for i,item in keep.items():
                added=sorted(set(item['P6G'])-set(item['P6F']));record=dict(samples=len(pairs),old_hits=len(item['P6F']),new_hits=len(item['P6G']),additional=len(added),example=pairs[added[0]]if added else None)
                if record['old_hits']+record['new_hits']:print(item['name'],record,flush=True)
                out[item['name']]=record
    (D/'joint_audit.json').write_text(json.dumps(dict(P6G_sha=sha(G/'simulation/assets/trunk.stl'),results=out),indent=2,default=lambda a:a.tolist()))
if __name__=='__main__':scan()
