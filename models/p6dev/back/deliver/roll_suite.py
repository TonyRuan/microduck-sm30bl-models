from verify_roll import *
from multiprocessing import Pool
def cases():
 yield {}
 for key,seq in dict(pitch=[-2,2],roll=[-2,2],mass=[200,230,240,300],wait=[1.8,2.2],mu=[.55,.9],ratio=[.9],lag=[3,7]).items():
  for v in seq:yield {key:v}
def work(c):
 z,a=run(np.load(files),**c);u=z['up'];ok=bool(u[0]<-.90 and abs(u[1])<.045 and abs(u[2]-.35)<.045 and z['speed']<.12)
 return dict(case=c,up=u,ready=ok,stop_Nm=z['stop_Nm'].max(),over_deg=z['over_deg'].max(),mechanical_speed=z['max_speed'].max(),driving_speed=z['drive_speed'].max(),peak5_head=z['peak5_head'],peak5_ground=z['peak5_ground'],qvel_norm=z['speed'])
files=ROOT/'deliver/back_roll.npy' if (ROOT/'deliver').is_dir() else ROOT/'back_roll.npy'
if __name__=='__main__':
 with Pool(2)as pool:
  tests=list(pool.imap(work,cases()))
 for t in tests:print(t['case'],int(t['ready']),np.round([t[k] for k in ['stop_Nm','over_deg','mechanical_speed','peak5_head']],3),flush=True)
 save(files.with_name('roll_matrix.json'),tests)
