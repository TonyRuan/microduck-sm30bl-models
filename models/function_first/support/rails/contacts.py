from isolate import *
f=g.fcl;g.request=f.CollisionRequest(num_max_contacts=30,enable_contact=True)
out={}
for stl in [audit.R/'fit_42/revisions/trunk.stl',HERE/'trunk.stl']:
    audit.replace(g,i,stl,np.eye(4));rows=[]
    for leg in ('left_leg','right_leg'):
        for key,a,hit in res[leg]['hits']:
            q=np.zeros(15);q[g.joint_names.index(key)]=np.radians(a)
            g.contacts(q)
            for _,k in hit:
                j=g.names.index(k);ans=f.CollisionResult()
                f.collide(g.objects[i],g.objects[j],g.request,ans)
                pts=np.array([v.pos for v in ans.contacts])
                rows.append(dict(key=key,deg=a,other=k,xyz=pts))
                print(stl.parent.name,k,a,len(pts),np.round(pts.mean(0),3) if len(pts) else 'none')
    out[stl.parent.name]=rows
save(HERE/'contacts.json',out)
