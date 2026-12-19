from pathlib import Path
import json,csv,shutil,hashlib,sys
import numpy as np
D=Path(__file__).resolve().parent;B=D/'report';B.mkdir(exist_ok=True)
S=D.parents[1]/'release15/MicroDuck_SM30BL_P1/simulation'
def copy(a,b):b.parent.mkdir(exist_ok=True);shutil.copyfile(a,b)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def dump(p,z):p.write_text(json.dumps(z,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def read(p):return json.loads(p.read_text())
def code():
 core=(D/'ballistic.py').read_text().split('def search(')[0]
 core=core.replace("S=D.parents[1]/'release15/MicroDuck_SM30BL_P1/simulation'","S=D")
 core+=(D/'pulse.py').read_text().split('from ballistic import *')[1].split("if __name__")[0]
 core+=(D/'alternatives.py').read_text().split('from pulse import *')[1].split('def replay')[0]
 core+=(D/'stroke.py').read_text().split('from ballistic import *')[1].split("if __name__")[0]
 core=core.replace("if not base else np.load(base)['x']","if not base else base['x']")
 core=core.replace("np.savez(D/(name+'.npz')","np.savez(name+'.npz'")
 (B/'replay.py').write_text(core+(D/'entry.py').read_text())
 copy(S/'bounds.json',B/'bounds.json')
 (B/'requirements.txt').write_text('mujoco==4.1.0\nnumpy==2.5.5\ncma==4.6.0\n')
def build(params):
 runs={};csvrows=[['模型','脉冲','目标变化率 °/s','保持方式','质量 kg','腾空 ms','离地竖速 m/s','质心腾空上升 mm','足底净空 mm','终态倾角 °','左膝限幅 ms','右膝限幅 ms','左踝限幅 ms','右踝限幅 ms','角度越界 °','非足底或自碰撞接触数','峰值角速率 rad/s','最大正功角速率 rad/s','模拟终点质心速率 m/s']]
 for name,model,xml,key,rate,ng,opts in params:
  out=B/'runs';out.mkdir(exist_ok=True)
  src=D/(key+'.npz');x=np.load(src)['x'].tolist();data=dict(model=model,xml_sha256=sha(xml),name=name,rate=rate,cma_population=13,generations=ng,seed=3917,opts=opts,x=x)
  for mode in ['hold','linear']:
   z=read(D/(key+'_'+mode+'.json'))
   data[mode]=z;e=z['jump']
   vals=[z['kg'],e['flight_ms'],e['takeoff_m_s'],e['rise_mm'],e['clearance_mm'],z['end_tilt_deg'],*[z['axes'][s+'_'+j]['sat_ms']for j in ['knee','ankle']for s in ['left','right']],z['out_deg'],z['other_contacts'],z['speed_rad_s'],z['drive_speed_rad_s'],z['end_v_m_s']]
   csvrows.append([model,name,rate,mode,*[round(x,6)for x in vals]])
  dump(out/(name+'.json'),data)
 with (B/'results.csv').open('w',encoding='utf-8-sig',newline='')as f:csv.writer(f).writerows(csvrows)
 copy(D/'stroke.json',B/'stroke.json')
if __name__=='__main__':
 xml=S/'balance.xml'
 p=[('p1_120','P1',xml,'p120',120,45,{}),('p1_seed','P1',xml,'p240',240,45,{}),('p1','P1',xml,'repeat',240,38,{}),('p1_spring','P1 + 双膝扭簧',xml,'spring',240,38,dict(kk=2.,kz=-42.,gram=10))]
 if len(sys.argv)>1:
  xml2=Path(sys.argv[1])
  p.append(('p2','P2',xml2,'final',240,38,{}))
  if (D/'finalspring_hold.json').is_file():p.append(('p2_spring','P2 + 双膝扭簧',xml2,'finalspring',240,38,dict(kk=2.,kz=-42.,gram=10)))
  if (D/'final120_hold.json').is_file():p.append(('p2_120','P2',xml2,'final120',120,45,{}))
 code();build(p)
