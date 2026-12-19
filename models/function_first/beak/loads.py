from base import *
P=D/'stats'
import hashlib
q=read(P/'mesh.json')
g,r=[read(P/(k+'.json'))['mass']for k in ('guard','head_R')]
for k in ('guard','head_R'):
 assert q[k]['print_sha256']==read(P/(k+'.json'))['sha256']
v=q['spacers']['volume_mm3']*.0027
b=4*np.pi*1.5**2*27*.79*.00785
mass=dict(guard=g,head_R=r,bolt_extra=b,sleeves=v,delta=g+r-read(A/'head/mass.json')['head_R']+v+b)
(D/'mass.json').write_text(json.dumps(mass,indent=2));print(mass,q['guard']['com_mm'])
headpts=np.vstack([mesh(n).vertices for n in head])
guard=tr.load_mesh(D/'cad/guard.stl')
rows=[]
for alpha in (0,15,30,45,60,75,85,90,91,92,93,94,95,100):
 a=np.radians(alpha);u=np.array([np.sin(a),0,-np.cos(a)])
 X=np.array([147,87,320])+8*u
 row=dict(pitch=alpha,margin_mm=float(max(guard.vertices@u)-max(headpts@u)),toe_mm=X.tolist())
 for k,p in [('head_pitch',[44.872,26,301.289]),('rear_mount',[-19.077,-10.18,338.217])]:
  row[k+'_Nm_at_10N']=float(abs(np.cross(X-p,-u)[1])*.01)
 rows.append(row);print(alpha,round(row['margin_mm'],1),round(row['head_pitch_Nm_at_10N'],3))
(P/'support.json').write_text(json.dumps(rows,indent=2))
