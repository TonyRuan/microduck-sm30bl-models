"""Load the reference CAD guard with the one-piece face from the mass review."""
from pathlib import Path
import numpy as np, sys, hashlib, json
ROOT=Path(__file__).resolve().parents[2]
TRAIN=ROOT/'fit_42/training'
sys.path.insert(0,str(TRAIN))
from cad_guard import CadGuard as FitGuard

class CadGuard(FitGuard):
    """Same exclusions as fit_42. Four cosmetic items replaced by face_one."""
    def __init__(self):
        super().__init__()
        path=ROOT/'weight_review/face'
        cfg=json.loads((path/'check.json').read_text())
        raw=(path/'face_one.stl').read_bytes()
        assert hashlib.sha256(raw).hexdigest()==cfg['sha256']
        n=int.from_bytes(raw[80:84],byteorder='little')
        assert len(raw)==84+50*n
        dtype=np.dtype([('normal','<f4',3),('v','<f4',(3,3)),('attr','<u2')])
        triangles=np.frombuffer(raw,dtype=dtype,count=n,offset=84)['v'].reshape(-1,3).astype(float)
        triangles+=np.array(cfg['bed_offset'])
        xyz=triangles[:,[2,0,1]]+np.array([130.,0.,0.])
        pts,idx=np.unique(xyz,axis=0,return_inverse=True)
        faces=idx.reshape(-1,3).astype(np.int32)
        assert np.allclose(np.ptp(pts,axis=0),np.array(cfg['dimensions_mm'])[[2,0,1]])
        slot=self.names.index('skin/face')
        self.names[slot]='skin/face_one'
        self.mid[slot]=(pts.max(axis=0)+pts.min(axis=0))*.5
        self.half[slot]=np.ptp(pts,axis=0)*.5
        mesh=self.fcl.BVHModel();mesh.beginModel(len(pts),len(faces));mesh.addSubModel(pts,faces);mesh.endModel()
        self.objects[slot]=self.fcl.CollisionObject(mesh)
        removed=[self.names.index('skin/'+i) for i in ['eye_ring','camera_blank','lamp_blank']]
        self.pairs=self.pairs[~np.isin(self.pairs,removed).any(axis=1)]
