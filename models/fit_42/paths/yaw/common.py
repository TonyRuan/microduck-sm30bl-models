from pathlib import Path
import sys,numpy as np, json,hashlib,trimesh,manifold3d as md
D=Path(__file__).resolve().parent
FIT=D.parents[1]
ROOT=FIT.parent
sys.path.insert(0,str(FIT/'print/audit'))
from penetration import BooleanStation
from open_heads import solid,as_mesh,pin
from join import gather,clashes
from bolt_access import ports,read,HERE
from verify import transform_for
from scipy.spatial.transform import Rotation
from functools import lru_cache
STOCK=D/'stock'
REV=FIT/'revisions'
ROUTES={r['seq']:r for r in read(HERE/'routes.json')}
class StockStation(BooleanStation):
 def mesh(self,i):
    file=STOCK/(self.names[i]+'.stl')
    return trimesh.load_mesh(file) if file.is_file() else super().mesh(i)

def membership(st,seq):
 t=ROUTES[seq]
 return gather(st,t['moving']),gather(st,t['fixed'])
def out(name,res):
 (D/name).write_text(json.dumps(res,indent=1)+'\n')
def hashfile(f):return hashlib.sha256(f.read_bytes()).hexdigest()
