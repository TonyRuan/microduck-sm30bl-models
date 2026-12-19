"""Independent XML knee check against the installed triangle meshes and first-contact CAD records."""
from proxy import *
from scipy.optimize import brentq
def run():
 cert=read(D/'knee/points.json')
 g=Guard(H/'seat.xml',exact=True)
 result={}
 for stem in ('seat','balance'):
  doc=ET.parse(H/(stem+'.xml'));out={}
  for side,sg,j in [('left',1,3),('right',-1,13)]:
   anchor=g.anchors[j];axis=g.axes[j]
   item=doc.find(f'.//body[@name="{side}_knee_link"]')
   assert np.allclose(arr(item.find('joint'),'axis'),axis)
   assert np.allclose(arr(item.find('joint'),'range'),g.lim[j])
   shin=g.names.index(side+'_shin')
   for kind,other in [('thigh',side+'_thigh'),('hip_F01',side+'_hip_pitch/F01_fixed_saddle')]:
    n=side+'_knee_'+kind
    p=doc.find(f'.//geom[@name="{n}_pad"]');q=doc.find(f'.//geom[@name="{n}_tip"]')
    assert doc.find(f'.//pair[@geom1="{n}_pad"][@geom2="{n}_tip"]') is not None
    x=arr(p,'pos')-arr(item,'pos')
    y=arr(q,'pos')
    radius=arr(p,'size')[0]+arr(q,'size')[0]
    a=g.names.index(other)
    def rot(theta):return Rotation.from_rotvec(np.radians(sg*theta)*axis).as_matrix()
    def proxy(t):return np.linalg.norm(x-rot(t)@y)-radius
    def dist(t):
     M=rot(t)
     g.objects[shin].setTransform(fcl.Transform(M,anchor-M@anchor))
     return fcl.distance(g.objects[shin],g.objects[a],fcl.DistanceRequest(),fcl.DistanceResult())
    first=sg*brentq(proxy,50.,52.)
    lo,hi=50.,52.
    for iteration in range(22):
     mid=(lo+hi)/2
     if dist(mid)>0:lo=mid
     else:hi=mid
    c=cert[side][kind];ref=c['first_contact_deg'];at50=dist(50)
    assert abs(first-ref)<.0001 and abs(sg*lo-ref)<.0001,(n,ref,first,sg*lo)
    assert abs(c['at_50']['gap_mm']-at50)<.0001
    out[n]=dict(cad_gap_at_limit_mm=at50,first_contact_from_points_deg=ref,first_contact_from_installed_cad_deg=sg*lo,first_contact_from_xml_spheres_deg=first)
  print(stem,out,flush=True);result[stem]=dict(xml_sha256=sha(H/(stem+'.xml')),pairs=out)
 save(here/'knee.json',result)
if __name__=='__main__':run()
