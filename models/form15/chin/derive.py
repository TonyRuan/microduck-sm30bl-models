from base import *
import hashlib
def derive():
 props=dict(parts=[],sha256={},delta_g=0.)
 for k in ['head_L','head_R']:
  new=read(D/'stats'/f'{k}.json');old=masses[k]
  p=D/'cad'/f'{k}.stl'
  props['sha256'][k]=hashlib.sha256(p.read_bytes()).hexdigest()
  assert new['sha256']==hashlib.sha256((D/'print'/f'{k}.stl').read_bytes()).hexdigest()
  m=tr.load_mesh(p);assert m.is_volume
  props['parts']+=[dict(name='removed_'+k,mass_g=-old['mass_g'],com_cad_mm=old['com_cad_mm'],unit_inertia_m2=old['unit_inertia_m2']),dict(name=k,mass_g=new['mass'],com_cad_mm=m.center_mass.tolist(),unit_inertia_m2=(m.moment_inertia/m.volume*1e-6).tolist())]
  props['delta_g']+=new['mass']-old['mass_g']
 print('net g',props['delta_g'])
 (D/'properties.json').write_text(json.dumps(props,indent=2))
if __name__=='__main__':derive()
