from static import *
def compare():
 g=Guard(O/'seat.xml')
 items={}
 check={}
 for f in sorted((R/'out').glob('*/*_cad.json')):
  hits=read(f)['other_hits']
  if not hits:continue
  q=np.load(f.with_name(f.stem[:-4]+'.npz'))['qpos'][:,-15:]
  for key,ids in hits.items():
   ob=[g.names.index(k)for k in key.split(' <> ')];m,t=g.fk(q[ids]);n=0;cnt=0;fresh=[]
   for u,l,ix in zip(m,t,ids):
    for a in ob:g.objects[a].setTransform(fcl.Transform(u[g.node[a]],l[g.node[a]]))
    x=fcl.collide(*[g.objects[a]for a in ob],fcl.CollisionRequest(),fcl.CollisionResult())
    n+=int(x!=0)
    if not x:fresh.append(ix)
   tag=f.parent.name+'/'+f.stem
   check.setdefault(tag,{})[key]=dict(hits=len(ids),original=n,added=fresh)
   flags=items.setdefault(key,[0,0]);flags[0]+=len(ids);flags[1]+=n
   if len(ids)>n:print(tag,key,len(ids),n,'extra',len(fresh),np.rad2deg(q[fresh[0]]).round(1),flush=True)
 print(items)
 save(D/'matched.json',dict(rows=check,totals=items))
if __name__=='__main__':compare()
