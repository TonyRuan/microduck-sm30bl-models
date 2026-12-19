from gate import *
import sys
def export(k,rate):
 e=Probe(xml,bounds=xml.parent/'bounds.json')
 offset,r=cmd(k);assert r==rate
 for l in [False,True]:
  stem='jump/raw/'+str(r)+('_linear' if l else '_hold')
  z=e.run(offset,r,linear=l,trace=stem+'.npz')
  print(k,l,z['primary'],z['stable'],[round(float(z[f]),4)for f in ['max_tilt_deg','end_tilt_deg','peak_rad_s','sat_ms','other_contacts','limit_margin_deg','end_joint_speed_rad_s','end_base_rad_s']],flush=True)
 return offset
if __name__=='__main__':
 x=read(Path('jump/commands.json')) if Path('jump/commands.json').exists() else {}
 for k in sys.argv[1:]:
  rate=cmd(k)[1];x[str(rate)]=export(k,rate)
 for base,file in [('old120','final120'),('old240','final')]:
  data=np.load('../../p2study/push/'+file+'.npz')['u']
  x[base]=data-old.key_ctrl[0]
 x['names']=[old.actuator(i).name for i in range(15)]
 x['file_sha256']=digest(xml)
 save(Path('jump/commands.json'),x)
