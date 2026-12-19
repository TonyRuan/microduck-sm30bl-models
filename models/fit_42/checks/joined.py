"""Final build with the tray in the shell assembly and every previously fitted port bolt."""
from motion import *
from assembly_checks import covers
from bolt_access import OUT
from entry import search
import csv
class FinalBench(Bench):
    def __init__(self):
        super().__init__()
        # Model tray screw, nut and head, and fascia screws. They are only present
        # when their receiving groups are installed.
        tray=read(OUT/'tray/tray.json')
        self.parts=list(self.parts)
        sh=np.array(read(OUT/'frame/placement.json')['official_trunk_shift_before_scaling'])
        scale=read(OUT/'frame/placement.json')['scale']
        bolts=[];front=[]
        installed=[md.Manifold.cube(tray['cargo_size_xyz_mm']).translate(tray['cargo_min_mm'])]
        for s in (1,-1):
            n=np.array([0.,s,0])
            for x,z in tray['holes_XZ_mm']:
                p=np.array([x,s*tray['tab_mating_plane_abs_y_mm'],z])
                bolts.extend([pin(1.5,p,n,-8.,6.),pin(2.85,p,n,6.,7.65)])
                installed.append(pin(3.18,p,n,-5.9,-3.5)-pin(1.506,p,n,-6.,-3.4))
            for z in (124.5,139.):
                p=(np.array([81.25,s*31,z])+sh)*scale
                n=np.array([1.,0.,0.])
                front.extend([pin(1.5,p,n,-4.64,3.36),pin(2.85,p,n,3.366,5.016)])
        for key,group in [('cargo_and_nuts',installed),('tray_bolts',bolts),('panel_bolts',front)]:
            i=len(self.names);self.names.append(key);self.solids.append(None)
            self.parts.append(dict(motion=None,name=key))
            self.low=np.vstack([self.low,np.zeros(3)]); self.high=np.vstack([self.high,np.zeros(3)])
            self.replace(i,md.Manifold.batch_boolean(group,md.OpType.Add))
    def check_bolt(self,row):
        spec=portspec[row['receiver'],row['joint']]
        n=np.array(spec['normal'])
        selected=set(row['moving']+row['fixed'])
        idx=self.members(selected)
        def hits(shape):
            v=as_mesh(shape)
            probe=component(v.vertices,v.faces)
            ids=idx[np.all(np.minimum(self.high[idx],v.bounds[1])-np.maximum(self.low[idx],v.bounds[0])>1.e-4,axis=1)]
            out={}
            for i in ids:
                if fcl.collide(probe,self.solids[i],fcl.CollisionRequest(),fcl.CollisionResult()):
                    vol=(shape^self.body(i)).volume()
                    if vol>.0001:out[self.names[i]]=round(vol,6)
            return out
        ans=[]
        for i,h in enumerate(spec['holes']):
            p=np.array(h)
            head=hits(pin(2.85,p,n,3.505,13.15))
            shaft=hits(pin(1.50,p,n,-4.5,11.5))
            driver=hits(pin(1.16,p,n,5.16,20.15))
            approach=hits(pin(2.85,p,n,13.15,120.))
            if any([head,shaft,driver]):print('Hardware warning',row['seq'],i+1,head,shaft,driver,flush=True)
            alt=None
            if approach and not head and not driver and not shaft:
                alt=search(self,selected,p,n)
                print('side',row['seq'],i+1,alt,flush=True)
            ans.append(dict(seq=row['seq'],hole=i+1,head=head,shaft=shaft,driver=driver,long_approach=approach,side=alt))
        return ans
def assembled():
    init=plan()
    final=[]
    for r in init:
        k=r['seq']
        if k==32:
            final.append(dict(seq=310,d=[-1,0,0],moving=['rear_tray','cargo_and_nuts'],fixed=r['fixed'].copy()))
        if k>=32:
            group=r['moving'] if k==34 else r['fixed']
            group.extend(['rear_tray','cargo_and_nuts'])
            if k>33:group.append('tray_bolts')
        final.append(r)
    prior=final[-1]['fixed']+final[-1]['moving']
    for i,key in enumerate(['face','eye_ring','camera_blank','lamp_blank']):
        final.append(dict(seq=370+i,d=[1,0,0],moving=[key],fixed=prior.copy()))
        prior.append(key)
        if i==0:prior.append('panel_bolts')
    return final
if __name__=='__main__':
    cli=argparse.ArgumentParser();cli.add_argument('numbers',nargs='*',type=int);cli.add_argument('--tag',default='all')
    cli.add_argument('--step',type=float,default=.1)
    args=cli.parse_args()
    st=FinalBench()
    angle=0
    rows=assembled()
    result=[];bolts=[]
    for row in rows:
        k=row['seq']
        if not args.numbers or k in args.numbers:
            if angle!=row.get('mouth_deg',0.):angle=row.get('mouth_deg',0.);st.open_bill(angle)
            if not row.get('lock_only'):
                info=st.test(row,args.step)
                result.append(info)
                print(k,'travel',info['end_mm'],'samples',info['poses'],'max',round(info['peak_mm3'],6),list(info['collisions'])[:4],flush=True)
            if k<=36:bolts.extend(st.check_bolt(row))
        st.ready.add(k)
    (HERE/(args.tag+'.json')).write_text(json.dumps(result,indent=2)+'\n')
    (HERE/(args.tag+'_bolts.json')).write_text(json.dumps(bolts,indent=2)+'\n')
