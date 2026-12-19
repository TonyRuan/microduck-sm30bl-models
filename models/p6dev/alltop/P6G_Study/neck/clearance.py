"""Secondary assembly clearance trim at upper head yaw limit; independent of SIMP objective."""
from report import *
from extract import export
j=read(ROOT/'compact_small/outputs/frame/placement.json')['joints']['head_yaw']
def R(angle):
 return tm.transformations.rotation_matrix(np.radians(angle),j['axis'],j['center'])[:3]
def m(k):return solid(stl_world(k,path(k,'s58'if k=='head_pitch_yaw'else pick[k])))
def main():
 a=m('head_pitch_yaw');b=m('head_yaw_roll')
 box=md.Manifold.cube([10,13,11]).translate([35.5,13.,339.])
 target=path('head_pitch_yaw','relief')
 env=md.Manifold.batch_hull([b.transform(R(q))^box for q in [5.,6.5,8.]])
 tool=env.minkowski_sum(md.Manifold.sphere(.63,28))
 print('cut', (a^tool).volume(), 'land_loss', ((a^tool)^guards('head_pitch_yaw')).volume(),flush=True)
 u,e,loss=export('head_pitch_yaw',a-tool,target)
 c=solid(stl_world('head_pitch_yaw',target))
 arcs=np.linspace(-10.,8.,73)
 gap={name:{str(q):p.min_gap(b.transform(R(q)),2.)for q in arcs}for name,p in [('before',a),('after',c),('P6F',solid(loadpart('head_pitch_yaw')))]}
 save(D/'yaw.json',gap)
 print('new gap',min(gap['after'].values()),'old gap',min(gap['before'].values()),flush=True)
 run('head_pitch_yaw',['relief'],grids['head_pitch_yaw'])
if __name__=='__main__':main()
