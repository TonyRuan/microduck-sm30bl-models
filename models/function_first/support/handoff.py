from abdomen import *
import tempfile,trimesh
def run():
    x=73;vs=rail(x)
    segments=[trimesh.convex.convex_hull(vs[(vs[:,1]*k)>0]) for k in [1,-1]]
    with tempfile.TemporaryDirectory(dir=D) as tmp:
        path=Path(tmp)/'dummy.stl';trimesh.util.concatenate(segments).export(path)
        plus=bracket+[dict(key='drive65',body='torso',g=65,com_mm=[70,35,225]),dict(key='belly',body='torso',g=10,com_mm=[70,0,145],stl=path)]
        d=Duck(plus)
    grp=d.group[0];active=grp[1]!=d.names.index('belly')
    d.group[0]=(grp[0][active],grp[1][active])
    def clearance(n):
        d.pose(n=n)
        row=next(d.anchors());normal,pts=row[:2]
        return pts[0]@normal-max(vs@normal)
    cross=brentq(clearance,-14,-8,xtol=1e-8)
    d.group[0]=grp
    records={}
    f=d.g.fcl;i=d.g.names.index('belly')
    same=[u for j,u in enumerate(d.g.names) if u not in ['belly','trunk'] and d.g.node[j]==0 and f.collide(d.g.objects[i],d.g.objects[j],d.g.request,f.CollisionResult())]
    for n in (-20,-15,-12,cross-.1,cross-.01,cross,cross+.01,cross+.1,-10,-6,0,10):
        d.pose(n=n)
        for j,row in enumerate(d.anchors()):
            a=d.loads(row)
            z=balance(d,a,.05,(0.,.3),split=True)['results']
            if z[0]['min_peak_nm'] is None:continue
            contacts=z[0]['contacts']
            forces={k:sum(q['force_N'][2] for q in contacts if q['name']==k) for k in ['guard','belly','skin/left_foot','skin/right_foot']}
            hits=d.g.contacts(d.q)
            a.update(n=n,combined=z,cad_hits=hits,force_by_part=forces)
            records[f'{n:.5f}_{j}']=a
            print(round(n,5),np.round(list(forces.values()),3),np.round(z[0]['joint_Nm'][[2,5,6,12]],3),round(z[0]['min_peak_nm'],3),round(z[1]['min_peak_nm'],3),len(hits),flush=True)
    print('fixed hits',same)
    save(D/'handoff.json',dict(crossover_neck_deg=cross,weight_N=d.weight,other_fixed_hits=same,joints=d.joints,records=records))
if __name__=='__main__':run()
