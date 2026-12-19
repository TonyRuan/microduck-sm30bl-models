from mixed import *
def detail():
 g=setup(mix());data={}
 X={}
 def ox(i,new):
  key=(i,new)
  if key not in X:
   n,b,v,f=(g.raw if new else g.old)[i];p=tr.Trimesh(v,f)
   x=md.Manifold(md.Mesh64(np.array(p.vertices,order='C'),np.array(p.faces,dtype='uint64',order='C')))
   assert x.status()==md.Error.NoError,(i,n)
   X[key]=x
  return X[key]
 def compare(i,j,r,x):
  get=lambda b:np.column_stack([r[g.node[b]],x[g.node[b]]])
  out=[]
  for new in (False,True):
   a=ox(i,new).transform(get(i));b=ox(j,new).transform(get(j))
   out.append((a^b).volume())
  return out
 def compute(seq,key,ids):
  rr,tt=g.fk(seq)
  pairs=read(D/f'mix_{key}.json')[key]['contacts']
  out={};print('testing',key,flush=True)
  for pair in pairs:
   i,j=[g.names.index(k)for k in pair.split(' <> ')];events=[]
   for q,num,r,x in zip(seq,ids,rr,tt):
    for z in [i,j]:g.objects[z].setTransform(fcl.Transform(r[g.node[z]],x[g.node[z]]))
    if coll(g.objects[i],g.objects[j]):
     events.append((num,{g.joints[m]:float(round(np.rad2deg(q[m]),5))for m in np.nonzero(q)[0]},*compare(i,j,r,x)))
   print(pair,len(events),np.max(np.array([t[2:]for t in events]),axis=0),flush=True)
   out[pair]=events
  data[key]=out
 axes=np.vstack([np.eye(15)[i,None,:]*np.linspace(a,b,31)[:,None] for i,(a,b)in enumerate(g.lim)])
 compute(axes,'axes',range(len(axes)))
 seq=[];ids=[]
 for p in sorted((G.parent/'out/nominal_new').glob('*.npz')):
  q=np.load(p)['qpos'][::100,-15:]
  seq.extend(q);ids.extend([p.stem+'/'+str(i*100)for i in range(len(q))])
 compute(np.array(seq),'poses',ids)
 save(D/'contact_depths.json',data)
if __name__=='__main__':detail()
