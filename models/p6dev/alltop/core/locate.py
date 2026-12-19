from report import *
K=T/'P6F_Sim/P6'
def hardware_mesh():
 with np.load(K/'geom/hardware.npz',allow_pickle=False)as a:
  for i,(name,j)in enumerate(json.loads(str(a['meta']))):
   if name=='neck_pitch/moving_port_heads':return tm.Trimesh(a['v'+str(i)],a['f'+str(i)])
if __name__=='__main__':
 h=hardware_mesh();p=solid(h)
 for q in h.split():print(q.bounds)
 for name,m in [('old',orig('trunk')),('97',tm.load('cad/trunk.stl')),('99',tm.load('trials/trunk_99/cad.stl')),('90',tm.load('trials/trunk_90/cad.stl'))]:
    o=solid(m);g=(p^o)
    print(name,o.volume(),o.min_gap(p,.5),g.volume(),g.bounding_box(),g.status())
    for b in sorted(g.decompose(),key=lambda e:-e.volume())[:4]: print(b.volume(),b.bounding_box())
