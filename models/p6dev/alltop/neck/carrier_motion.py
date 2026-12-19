from sweep import *
def inspect(tag):
 j=read(ROOT/'compact_small/outputs/frame/placement.json')['joints']
 def R(n,a):return tm.transformations.rotation_matrix(np.radians(a),j[n]['axis'],j[n]['center'])
 I=np.eye(4)
 poses={'head_pitch':[((r,y),R('head_roll',-r)@R('head_yaw',-y))for r in [-8,-4,0,4,8,11]for y in [-10,-6,-2,2,5,8]],'head_yaw':[(float(a),R('head_roll',-a))for a in np.arange(-8,11.001,.5)],'head_roll':[(0.,I)],'mouth':[(int(b),R('mouth',b))for b in range(31)]}
 n='head_carrier';B=get(G/'simulation/seat.xml')
 B[k]=('head_yaw',stl_world(k,D/f'print/{k}.stl'))
 old=get(SIM/'simulation/seat.xml');old[k]=('head_yaw',loadpart(k))
 sol=stl_world(n,path(n,tag));current=loadpart(n)
 prev=frame(current);nxt=frame(sol);records={}
 for nm,(node,item) in B.items():
  if nm==n:continue
  records[nm]={}
  for code,a,y in [('P6F',prev,old[nm][1]),('after',nxt,item)]:
   b=frame(y);res=[]
   for ang,T in poses[node]:
    b.setTransform(fcl.Transform(np.array(T[:3,:3]),np.array(T[:3,3])))
    d=fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
    res.append((float(d),ang))
   gap,deg=min(res)
   records[nm][code]=dict(min_gap_mm=gap,angle_deg=deg,samples=len(res),hit=sum(d<=0 for d,ang in res))
  if records[nm]['after']['min_gap_mm']<.35 or records[nm]['after']['min_gap_mm']<records[nm]['P6F']['min_gap_mm']-.5:print(nm,records[nm],flush=True)
 save(D/f'opened/sweep_{tag}.json',records)
if __name__=='__main__':inspect(sys.argv[1])
