from ranges import *
import csv
setup()
samples=[]
for f in sorted([*(P5/'verified').glob('*.npz'),*(P5/'retry').glob('*.npz')]):
 q=np.load(f)['qpos'][:,12:17];j=json.loads(f.with_name(f.stem+'_cad.json').read_text())
 hits=[(k,z)for k,z in j['hits'].items()if k=='body_R <> neck_pitch/rear_plugs']
 samples.append(dict(file=f.relative_to(P5).as_posix(),q=q,hits=hits))
m=np.rad2deg(np.vstack([r['q'] for r in samples]))
r={}
for j,pairs in [(5,[('body_R','neck_pitch/rear_plugs'),('body_R','neck_pitch/F01_fixed_saddle')]),(7,[('head_pitch_yaw','head_roll/F03_drive_cheek'),('head_pitch_yaw','head_yaw_roll')]),(8,[('head_roll/F02_moving_fork','head_carrier'),('head_yaw_roll','head_carrier'),('head_yaw_roll','mouth/REF_SM30BL_case')]),(9,[('head_R','lower_bill'),('head_L','lower_bill')])]:
 lo,hi=np.rad2deg(g.lim[j]);elo,ehi=float(m[:,j-5].min()),float(m[:,j-5].max())
 cases=[('physical',lo,hi),('observed_P5',elo,ehi),('suggested',*{5:(-54,16),7:(-8,6),8:(-6,9),9:(1,29)}[j])]
 for a,b in pairs:
  i,k=g.names.index(a),g.names.index(b)
  if g.node[k]!=j+1:i,k=k,i
  for name,l,h in cases:
   z=pair(j,i,k,l,h,eps=.0025)
   z.update(axis=g.joints[j],lo=l,hi=h,type=name)
   r[a+' <> '+b+' | '+name]=z
   print(name,a,b,round(l,3),round(h,3),round(z['lower_mm'],3),round(z['closest_mm'],3),flush=True)
   dump(D/'travel.json',dict(boundaries=r,files=[dict(path=d['file'],recorded_bodyR_plug_intersection=len(d['hits'][0][1])if d['hits']else 0,neck_max_deg=np.rad2deg(d['q'][:,0].max()))for d in samples],timesteps=len(m),samples_min_deg=m.min(0),samples_max_deg=m.max(0)))
