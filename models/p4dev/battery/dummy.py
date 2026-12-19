from produce import *
def shell(name,x,y,z,r,power):
 wall=1.20
 a=box(0,x,0,y,0,z)-box(wall,x-wall,wall,y-wall,wall,z+1)
 # Cable placeholder only for the battery mock-up.
 if power:a-=box(x/2-9.5,x/2+9.5,y/2-7.,y/2+7.,-1,wall+1)
 # Vertical 45-degree diamond for a removable pulling cord. Front wall remains full.
 a-=M.cube((wall+2.,r,r),True).rotate((45,0,0)).translate((wall/2,y/2,z/2))
 v=mesh(a)
 assert v.is_volume and len(v.split())==1 and np.allclose(v.extents,(x,y,z))
 g=D/'deliver/gauges';g.mkdir(parents=True,exist_ok=True);v.export(g/(name+'.stl'))
 src=ROOT/'p3dev/main/slice.mjs';wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
 z=subprocess.run(['node',str(src),str(wasm/'package/dist'),str(wasm/'defs'),'fit',name,'face15',str(g)],capture_output=True,text=True)
 if z.returncode:raise RuntimeError(z.stderr[-800:])
 d=json.loads(z.stdout);d.update(bounds_mm=v.bounds,solid_volume_mm3=v.volume)
 print(name,d['first'],d['mass'],d['layers'],flush=True)
 return d
if __name__=='__main__':
 a=shell('mock_battery_40x43x79',40,43,79,5.5,True)
 b=shell('mock_controller_18x42x75',18,42,75,5.5,False)
 dump(D/'mockups.json',{'mock_battery':a,'mock_controller':b})
