from align import *
def patch(stem):
 doc=et.parse(D/f'preproxy/{stem}.xml')
 loc=locate(doc);ct=doc.find('contact')
 for side,info in read(D/'knee/points.json').items():
  u=side+'_thigh';v=side+'_shin'
  legacy=doc.find(f'.//contact/pair[@geom1="col_{u}"][@geom2="col_{v}"]')
  ct.remove(legacy)
  # Separate full convex proxies for the original shin vs hip bridge pair.
  y=side+'_yaw_roll'
  tag=doc.find(f'.//contact/pair[@geom1="col_{v}"][@geom2="col_{y}"]')
  assert tag is not None
  for ix,key in enumerate([v,y]):
   off=loc[key][0]
   mesh=tm.load(S/asset(doc,key).get('file'))
   pts=tm.transform_points(mesh.vertices,loc[key][-1])-off
   name='check_'+key
   et.SubElement(doc.find('asset'),'mesh',name=name,vertex=vec(np.round(pts[ConvexHull(pts).vertices]*.001,10).ravel()))
   body=next(b for b in doc.findall('.//body') if b.find(f'geom[@name="vis_{key}"]') is not None)
   et.SubElement(body,'geom',attrib=dict(name=name,type='mesh',mesh=name,**{'class':'proxy'},contype='0',conaffinity='0'))
   tag.set(f'geom{ix+1}',name)
  a=loc[u][0];b=loc[v][0]
  for mode in ['thigh','hip_F01']:
   item=info[mode];theta=abs(item['first_contact_deg']);near=item['near_touch']
   R=Rot.from_euler('y',-theta,degrees=True).as_matrix()
   # Local proxy contact points on the first pair of colliding surfaces beyond joint travel.
   p0=np.array(near['shin_zero']);p1=R@(p0-b)+b
   n=np.array(near['thigh_or_F01'])-near['shin_at_sample'];n=n/np.linalg.norm(n)
   assert (n[2]>.75)
   names=[]
   for role,link,coord in [('pad','hip_pitch',p1-a+2*n),('tip','knee',p0-b-2*R.T@n)]:
    nm=side+'_knee_'+mode+'_'+role;names.append(nm);body=doc.find(f'.//body[@name="{side}_{link}_link"]')
    et.SubElement(body,'geom',attrib=dict(name=nm,type='sphere',size='0.002',pos=vec(.001*coord),density='0',**{'class':'proxy'},contype='0',conaffinity='0'))
   et.SubElement(ct,'pair',attrib=dict(legacy.attrib,geom1=names[0],geom2=names[1]))
 doc.write(S/(stem+'.xml'),encoding='utf-8',xml_declaration=True)
if __name__=='__main__':
 for stem in ('seat','balance'):patch(stem)
