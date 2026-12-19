from plates import *
import tempfile
def bev(label,s,edge=14.5,up=2.5):
 target=D/label
 for sub in ('cad','print','check'): (target/sub).mkdir(parents=True,exist_ok=True)
 k=s+'_foot';src=P/'simulation/assets'/(k+'.stl')
 c=center('ankle',s);m=tm.load(src);w0=m.volume
 geom=md.Manifold(md.Mesh64(np.array(m.vertices),np.array(m.faces,dtype=np.uint64)))
 h=40.047952
 slope=up/(28.53-edge)
 n=np.array([slope,0,1]);n=n/np.linalg.norm(n);dist=n@(c+[-edge,0,-h])
 model=geom.trim_by_plane(n,dist)
 assert model.status()==md.Error.NoError and len(model.decompose())==1
 tf=np.array(load(P/'checks'/(k+'.json'))['local_to_print'])
 for tol in [0,.0001,.0005,.001,.002,.004,.006]:
  p=(model.simplify(tol) if tol else model).to_mesh64()
  candidate=tm.Trimesh(p.vert_properties[:,:3],p.tri_verts)
  path=target/'cad'/(k+'.stl');candidate.export(path);v=tm.load(path)
  if not v.is_volume or v.body_count!=1:continue
  pp=target/'print'/(k+'.stl')
  v.copy().apply_transform(tf).export(pp)
  b=tm.load(pp)
  if b.is_volume and b.body_count==1 and np.max(abs(b.bounds[0]))<.01:break
 else:raise ValueError('Mesh')
 print(label,s,'raw loss',round(w0-v.volume,4),'tolerance',tol,'print bounds',b.bounds,flush=True)
 engine=Path('/tmp/microduck-slicer-cj4j/wasm')
 slicejs=(R/'release15/slice.mjs').read_text().replace('flat25:[4,4,25,false]','flat25:[4,4,25,true]')
 (D/'shellslice.mjs').write_text(slicejs)
 raw=subprocess.check_output(['node',str(D/'shellslice.mjs'),str(engine/'package/dist'),str(engine/'defs'),'frame',k,'flat25',str(target/'print')])
 trial=json.loads(raw);assert not trial['skips'] and trial['sha256']==sha(pp) and trial['supports_enabled']
 save(str(target/'check'/(k+'_slice.json')),trial)
 pts=original(s);pts[:,2]=-h+np.maximum(0,-pts[:,0]-edge)*slope
 rec=dict(name=k,side=s,height=h,edge=edge,up=up,power=1,mass_g=trial['mass'],removed_mm3=w0-v.volume,com_cad_mm=v.center_mass,unit_inertia_m2=v.moment_inertia/v.volume*1.e-6,volume_mm3=v.volume,sha256=sha(pp),cad_sha256=sha(path),bottom_mm=pts,bounds_mm=v.bounds-c,local_to_print=tf,fastener_clearance_mm=h-29.15)
 save(str(target/'check'/(k+'.json')),rec)
 print('mass',round(trial['mass'],4),'including supports',trial['total_g'],flush=True)
if __name__=='__main__':
 for side in ('left','right'):bev(sys.argv[1],side,*map(float,sys.argv[2:]))
