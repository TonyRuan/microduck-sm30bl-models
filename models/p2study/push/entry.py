def main():
 import argparse,hashlib
 p=argparse.ArgumentParser(description='Replay selected armature-limited jumps in MuJoCo, simulation only.')
 p.add_argument('run',help='case name from results.csv')
 p.add_argument('--xml',required=True,type=Path,help='matching MJCF with assets')
 p.add_argument('--trace',type=Path,help='write .npz traces to a new directory')
 p.add_argument('--search',type=Path,help='repeat CMA search, saving to an unused output stem')
 p.add_argument('--vertical',action='store_true',help='kinematic-only speed screen')
 a=p.parse_args();case=json.loads((D/'runs'/(a.run+'.json')).read_text())
 if hashlib.sha256(a.xml.read_bytes()).hexdigest()!=case['xml_sha256']:
  print('XML digest differs from recorded input. Replaying as a new variant.')
 t=variant(a.xml,**case['opts'])
 if a.vertical:print('Fixed foot vertical path',stroke(t))
 rate=case['rate']
 if a.search:
  if Path(str(a.search)+'.npz').exists():raise FileExistsError('Select a fresh search name.')
  ng=case['generations']
  seed=json.loads((D/'runs/p1_seed.json').read_text())['x']
  search(t,rate,str(a.search),ng,dict(x=np.asarray(seed)) if ng==38 else None)
  x=np.load(str(a.search)+'.npz')['x']
 else:x=np.asarray(case['x'])
 u=profile(t,x,rate)
 assert np.max(abs(np.diff(np.vstack([t.ctrl,u]),axis=0)))<=rate*DEG*.02+1.e-8
 if a.trace:a.trace.mkdir(parents=True,exist_ok=False)
 for mode in ['hold','linear']:
  result=t.score(u,tail=72,mode=mode,exact=True,trace=(a.trace/(mode+'.npz') if a.trace else None))
  expected=case[mode]
  print(mode,'observed',result['jump'],'recorded',expected['jump'])
  print('tilt / out / nonsole contacts / peak speed',*[result[k] for k in ['end_tilt_deg','out_deg','other_contacts','speed_rad_s']])
  if a.trace:(a.trace/(mode+'.json')).write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
