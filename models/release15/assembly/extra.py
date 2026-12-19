from review import *
import collections
st=init()
pn=D.parent/'MicroDuck_SM30BL_P1/print'
chk={}
for i,name in enumerate(st.names):
 k=name.split('/')[-1];f=pn/(k+'.stl')
 if f.exists() and k not in chk:
  x=trimesh.load_mesh(f);v=st.body(i).volume()
  chk[k]=dict(installed_mm3=v,printed_mm3=x.volume,sha256=hashlib.sha256(f.read_bytes()).hexdigest(),rel_pct=100*(x.volume-v)/v)
print('num',len(chk),sorted([(round(a['rel_pct'],5),k)for k,a in chk.items()]))
(D/'match.json').write_text(json.dumps(chk,indent=2))
st.ready=set(range(1,37))
for r in assembled():
 if r['seq'] in (30,31):
  st.ready=set(range(1,r['seq']));v=fasteners(st,r);print(r['seq'],v[0]);(D/f"fast{r['seq']}.json").write_text(json.dumps(v,indent=2))
st.ready=set(range(1,37))
A=np.array([i for i,c in enumerate(st.parts)if c['motion']=='mouth']); B=st.members(['head_L','head_R','face','panel_bolts','head_pitch','head_yaw','head_roll','head_carrier','neck_front','neck_rear','neck_pitch'])
print('mouth',len(A),len(B))
j=read(BASE/'fit_42/training/cad_guard/geometry.json')['joints']['mouth']
peaks={}
for q in np.arange(0.,20.01,.1):
 for i,n,v,box in st.probe(A,B,*about(j['axis'],j['center'],q)):
  k=st.names[i]+' | '+st.names[n]
  if v>peaks.get(k,{}).get('v',0):peaks[k]=dict(v=v,angle=q)
print(peaks)
(D/'mouth.json').write_text(json.dumps(dict(poses=201,angle_deg=[0,20],step_deg=.1,peaks=peaks,moving=[st.names[i]for i in A],fixed=[st.names[i]for i in B]),indent=2))
