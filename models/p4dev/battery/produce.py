from variant import *
import subprocess,hashlib
def test():
 d=D/'print';d.mkdir(exist_ok=True)
 f=D/'rear_tray.stl';part=tm.load_mesh(f);p=part.copy();p.apply_translation(-p.bounds[0]);p.export(d/f.name)
 src=ROOT/'p3dev/main/slice.mjs';wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
 z=subprocess.run(['node',str(src),str(wasm/'package/dist'),str(wasm/'defs'),'frame','rear_tray','grid35',str(d)],capture_output=True,text=True)
 if z.returncode:raise RuntimeError(z.stderr[-800:])
 v=json.loads(z.stdout);dump(D/'slicing.json',v);print('mass',v['mass'],'support',v['total_g'],'layers',v['layers'],'first',v['first'],flush=True)
 out={}
 for n,g,key in [('rear_tray',v['mass'],'rear_tray'),('battery',235,'battery'),('controller',100,'electronics')]:
  p=D/(n+'.stl');c=tm.load_mesh(p)
  assert c.is_volume and len(c.split(only_watertight=False))==1
  out[key]=dict(name=key,file=p.name,mass_g=g,com_cad_mm=c.center_mass,body='torso',key=key,unit_inertia_m2=c.moment_inertia/c.mass*1.e-6,bounds_mm=c.bounds,sha256=hashlib.sha256(p.read_bytes()).hexdigest(),sliced=(key=='rear_tray'))
 dump(D/'summary.json',dict(parts=out,extra_g=10,extra_center_mm=[-77,0,170],holes_xz_mm=[[-57.33333333,211.55555556],[-36.53333333,176.08888889]],y_mount_mm=40.88888889))
if __name__=='__main__':test()
