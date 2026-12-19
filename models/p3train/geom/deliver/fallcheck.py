from cadcheck import *
import sys
if __name__=='__main__':
 g=Guard()
 for name in sys.argv[1:]:
  out={}
  for p in sorted((D/name).glob('*.npz')):
   q=load(p);assert len(q)==2001
   t=time.time();d=g.audit(q);d['source_sha256']=sha(p)
   d['initial_ground_mm']=float(g.clearance(q[0]).min());d['final_ground_mm']=float(g.clearance(q[-1]).min())
   d['proxy_ground_mm']=float(np.load(p)['proxy_z'].min());d['final_up']=Rotation.from_quat(np.roll(q[-1,3:7],-1)).as_matrix()[2]
   out[p.stem]=d;dump(D/('falls_'+name+'.json'),out)
   print(name,p.stem,d['clashes'],d['outside_xml'],np.round([d['initial_ground_mm'],d['min_ground_mm'],d['final_ground_mm'],d['proxy_ground_mm']],2),list(d['hits'])[:3],round(time.time()-t,2),flush=True)
