from path import *
def probe(gs,holes,n):
    checks={'driver':(5.17,20.15,1.16),'M3x8_slide':(5.17,13.15,2.84),'long_approach':(5.17,120,2.85)}
    r={}
    f=[(name,collision_obj(mm))for name,mm in gs]
    for k,(start,end,radius) in checks.items():
        hits=[]
        for i,h in enumerate(holes):
            tool=collision_obj(trimesh(pin(h,n,start,end,radius)))
            for name,g in f:
                if fcl.collide(tool,g,fcl.CollisionRequest(),fcl.CollisionResult()):hits.append([i+1,name])
        r[k]=hits
    return r
def path_check():
 result={}
 root=D/'d4_x0'
 for side,start in [('left',12),('right',21)]:
    l=side+'_shin';info=load(root/(l+'.json'))
    shift=np.array(info['shift'])
    s=[(l,tm.load(root/(l+'.stl')))]
    k=group(side,'knee',[0,0,0])
    k0=[e for e in k if '_port_' not in e[0]]
    a=group(side,'ankle',shift)
    a1=a+[(name,loadpart(name).apply_translation(shift)) for name in names if name.startswith(side+'_ankle/fixed_')and '_port_' in name]
    foot=[('skin/'+side+'_foot',loadpart('skin/'+side+'_foot').apply_translation(shift))]
    v=load(C/'outputs/frame/placement.json')['skin_ports'][side+'_foot']
    for step,A,B,n,g in [(start,s,k0,[0,0,-1],info['ports'][0]),(start+1,s+k,a,[.01,0,1],info['ports'][1]),(start+8,foot,a1+k+s,[0,0,-1],[0,v['normal'],np.array(v['holes'])+shift])]:
        r=trial(A,B,n,.04)
        if step==start+8:
            r['shin_only']=trial(foot,s,n,.04)
        q=probe(A+B,np.array(g[2]),np.array(g[1]))
        print(step,r,q,flush=True)
        result[step]=dict(route=r,tool=q,moving=[z[0]for z in A],fixed=[z[0]for z in B])
        dump(D/'path.json',result)
if __name__=='__main__':path_check()
