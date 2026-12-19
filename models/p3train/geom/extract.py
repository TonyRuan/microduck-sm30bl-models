from reference import *
def extra():
 path=R/'fit_42/training/cad_guard'
 c=read(path/'geometry.json')['components'];k=[t['name']for t in c]
 arts=[t.attrib['name'].replace('vis_','').replace('__','/')for t in xml.findall('.//geom[@class="art"]')]
 visible=[a if a in k else 'skin/'+a for a in arts]
 omit={'skin/eye_ring','skin/camera_blank','skin/lamp_blank'}
 assert set(visible)<=set(k)
 data=[];raw={}
 with np.load(path/'triangles.npz')as arc:
  for i,t in enumerate(c):
   n=t['name']
   if n in visible or n in omit:continue
   v=arc[f'v{i}'].copy();f=arc[f'f{i}']
   if any(n.startswith(s+'_ankle/')for s in ['left','right']):v[:,1]+=(-10 if n.startswith('left')else 10)
   j=len(data);data.append([n,0 if not t['motion']else 1+names.index(t['motion'])])
   raw[f'v{j}']=v;raw[f'f{j}']=f
 np.savez_compressed(D/'hardware.npz',meta=np.array(json.dumps(data)),**raw)
 print(len(data))
if __name__=='__main__':extra()
