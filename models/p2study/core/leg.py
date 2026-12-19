from build import *
def leg(inward,shape,dest,basis='balance'):
 import trimesh as tm
 src=L/f'd{inward}_x0'
 create(shape,dest,basis)
 root=ET.parse(O/(dest+'.xml'));masses=read(O/(dest+'_mass.json'))
 for side in ['left','right']:
  k=side+'_shin';row=read(src/(k+'.json'));shift=np.array(row['shift'])
  ref=root.find(f'.//geom[@name="vis_{k}"]');anchor=-pos(ref)*1e3
  body=side+'_knee_link';ankle=side+'_ankle_link'
  b=root.find(f'.//body[@name="{body}"]')
  z=b.find(f'body[@name="{ankle}"]');z.set('pos',vec(pos(z)+shift*.001))
  for g in b.findall('geom'):
   if side+'_ankle'in g.get('name'):g.set('pos',vec(pos(g)+shift*.001))
  for v in masses:
   if v['name'].startswith(side+'_ankle') or v['key']==side+'_foot':v['com_cad_mm']=np.array(v['com_cad_mm'])+shift
   if v['key']==k:
    for j in ['mass_g','com_cad_mm','unit_inertia_m2']:v[j]=row[j]
  item=root.find('asset/mesh[@name="'+k+'"]')
  item.set('file',os.path.relpath(src/(k+'.stl'),O))
  v=tm.load(src/(k+'.stl')).apply_translation(-anchor)
  hull=O/(dest+'_col_'+k+'.stl');v.convex_hull.export(hull)
  root.find('asset/mesh[@name="col_'+k+'"]').set('file',hull.name)
  parts=[x for x in masses if x['body']==body];ms=np.array([x['mass_g']for x in parts])*.001
  centers=np.array([x['com_cad_mm']for x in parts])*.001;c=ms@centers/ms.sum()
  J=sum(w*(np.array(x['unit_inertia_m2'])+np.eye(3)*((v-c)@(v-c))-np.outer(v-c,v-c))for w,v,x in zip(ms,centers,parts))
  i=b.find('inertial');i.set('mass',str(ms.sum()));i.set('pos',vec(c-anchor*.001));i.set('fullinertia',vec(J[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
 save(O/(dest+'_mass.json'),masses)
 root.write(O/(dest+'.xml'),encoding='utf-8',xml_declaration=True)
if __name__=='__main__':
 for k in sys.argv[1:]:
  leg(int(k[1:]),dict(a='flat',b='m0',c='l0')[k[0]],k)
