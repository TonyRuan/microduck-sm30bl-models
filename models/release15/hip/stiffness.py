from pathlib import Path
import json,numpy as np,sys,hashlib
D=Path(__file__).resolve().parent;R=D.parent.parent;A=R/'agile_hardware/frame'
sys.path.insert(0,str(A))
import check
def run(dx):
 source=R/'fit_42/revisions/trunk.stl'
 cache=A/f'checks/trunk_stock_{dx}.json'
 if cache.exists()and (stock:=check.read(cache))['sha256']==hashlib.sha256(source.read_bytes()).hexdigest():pass
 else:stock=check.test('trunk',dx,source)
 new=check.test('trunk',dx,D/'cad/trunk.stl')
 eig=check.eigvalsh(new['stiffness'],stock['stiffness']);ratio=np.array(stock['compliance'])/new['compliance']
 print('result',dx,eig,ratio)
 check.save(D/f'stiffness_{dx}.json',dict(pitch_mm=dx,old=stock,new=new,retention_six=ratio.tolist(),retention_general=eig.tolist()))
if __name__=='__main__':
 for dx in sys.argv[1:]or[1.8]:run(float(dx))
