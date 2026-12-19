"""Secondary assembly clearance trim at upper head yaw limit; independent of SIMP objective."""
from report import *
from extract import export
j=read(ROOT/'compact_small/outputs/frame/placement.json')['joints']['head_yaw']
def R(angle):
 return tm.transformations.rotation_matrix(np.radians(angle),j['axis'],j['center'])[:3]
def m(k):return solid(stl_world(k,path(k,'s58'if k=='head_pitch_yaw'else 's63')))
def main():
 a=m('head_pitch_yaw');b=m('head_yaw_roll')
 box=md.Manifold.cube([10,13,11]).translate([35.5,13.,339.])
 target=path('head_pitch_yaw','ease')
 h=.105
 lo=np.array([34.,11.,337.]);hi=np.array([47.,27.,352.])
 edges=[np.arange(i,j,h)for i,j in zip(lo,hi)]
 occ=np.logical_or.reduce([grid(mesh(b.transform(R(q))^box),edges)for q in [5.,6.,7.,7.5,8.]])
 delta=gaussian_filter((edt(~occ)-edt(occ))*h,.95)
 tool=isosurface(.62-delta,lo+h*.5,h,.021)
 print('cut', (a^tool).volume(), 'land_loss', ((a^tool)^guards('head_pitch_yaw')).volume(),flush=True)
 u,e,loss=export('head_pitch_yaw',a-tool,target)
 c=solid(stl_world('head_pitch_yaw',target))
 arcs=np.linspace(-10.,8.,73)
 base=solid(loadpart('head_yaw_roll'))
 gap={name:{str(q):p.min_gap((base if name=='P6F'else b).transform(R(q)),2.)for q in arcs}for name,p in [('before',a),('after',c),('P6F',solid(loadpart('head_pitch_yaw')))]}
 save(D/'ease.json',gap)
 print('new gap',min(gap['after'].values()),'old gap',min(gap['before'].values()),flush=True)
 run('head_pitch_yaw',['ease'],grids['head_pitch_yaw'])
if __name__=='__main__':main()
