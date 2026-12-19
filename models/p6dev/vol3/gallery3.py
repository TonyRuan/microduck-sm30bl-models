from views import *
import base64
def enc(a):return base64.b64encode(np.ascontiguousarray(a,dtype='uint8')).decode('ascii')
def field(f,x):
 k=f.stem;p=f.parent.parent;g=p.name
 fn='head_'+k if k in 'LR' else k
 if g=='upper':
  lab=k[-1] if k in ['head_L','head_R']else k
  q=np.load(p/f'volume/field{lab}.npz');v=q['xyz'];a=~q['fixed'];r=q['rho'][:,a];h=read(p/f'volume/trace{lab}.json')['spec'].get('dx',1.)
 elif g=='core':
  q=np.load(p/f'data/{k}.npz');v=q['cell_xyz'];a=q['active'];r=q['density'];h=float(q['dx'])
 elif g=='limbs':
  q=np.load(p/f'fields/{k}.npz');v=q['cells'];a=q['active'];r=q['rho'];h=float(q['h'])
 else:
  q=np.load(p/(k+'.npz'));h=float(q['h']);v=q['origin']+(q['cells']+.5)*h;a=q['free'];r=q['rho']
 assert r.shape==(x['iterations'],x['variables']) and a.sum()==x['variables'],k
 orig=v.min(0);idx=np.rint((v-orig)/h).astype(int)
 assert idx.max()<256 and abs(v-(orig+idx*h)).max()<.001,(k,idx.max(),abs(v-(orig+idx*h)).max())
 pix=np.vstack((idx[a],idx[~a]))
 s=idx.max(0)+1
 y=np.clip(np.rint(r*255),0,255)
 # Save every actual iteration for the chosen section. Fixed cells are last, never variables.
 return dict(step=h,base=orig.tolist(),dim=s.tolist(),pts=enc(pix),r=enc(y),axis=int(np.argmax(s)))
def web():
 src=read(D/'results.json');files=parts()
 order=['head_L','head_R','lower_bill','face','body_L','body_R','trunk','rear_tray','left_yaw_roll','right_yaw_roll','left_roll_pitch','right_roll_pitch','head_carrier','head_pitch_yaw','head_yaw_roll','neck_front','neck_rear','F01_fixed_saddle','F02_moving_fork','F03_drive_cheek','F04_bearing_cover','left_thigh','right_thigh','left_shin','right_shin','left_foot','right_foot']
 src['parts'].sort(key=lambda d:order.index(d['id']))
 for x in src['parts']:
  f=files[x['id']];v=read(getpath(f));x.update(v);x['density']=field(f,x);print(f.stem,flush=True)
 t=(D/'view.html.in').read_text();(D/'index.html').write_text(t.replace('@@DATA@@',json.dumps(src,ensure_ascii=False,separators=(',',':'))))
if __name__=='__main__':web()
