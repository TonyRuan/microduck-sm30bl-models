"""Read the animated GLB's actual buffer and compare it to checked joint poses."""
import json,struct
import numpy as np
from scipy.spatial.transform import Rotation
from actions import planted
from reference import OUT

def main():
    raw=(OUT/'assembly/双足动作预览.glb').read_bytes()
    size=struct.unpack_from('<I',raw,12)[0]
    doc=json.loads(raw[20:20+size]); binary=memoryview(raw)[28+size:]
    anim=doc['animations'][0]
    layout=json.loads((OUT/'frame/placement.json').read_text())
    parts=json.loads((OUT/'assembly/parts.json').read_text())
    checks=json.loads((OUT/'validation/actions.json').read_text())['actions']
    poses=[p['q_deg'] for a in checks.values() if a['nominal_ok'] for p in a['records']]
    def values(accessor):
        a=doc['accessors'][accessor]; view=doc['bufferViews'][a['bufferView']]
        n={'VEC3':3,'VEC4':4,'SCALAR':1}[a['type']]
        return np.frombuffer(binary,dtype='<f4',count=a['count']*n,offset=view['byteOffset']+a.get('byteOffset',0)).reshape(-1,n)
    by_node={}
    for channel in anim['channels']:
        s=anim['samplers'][channel['sampler']]
        assert len(values(s['input']))==len(poses)
        by_node[(channel['target']['node'],channel['target']['path'])]=values(s['output'])
    nodes={n['name']:(i,n) for i,n in enumerate(doc['nodes'])}
    metal=np.array([[1.,0,0,0],[0,0,1.,0],[0,-1.,0,0],[0,0,0,1.]])
    max_t=max_r=0.
    for ix in np.unique(np.linspace(0,len(poses)-1,7,dtype=int)):
        maps=planted(layout['joints'],poses[ix])
        for p in parts:
            ni,node=nodes[p['name']]
            world=metal@maps[p['motion']]@p['matrix']
            t=node['translation'] if (ni,'translation') not in by_node else by_node[ni,'translation'][ix]
            q=node['rotation'] if (ni,'rotation') not in by_node else by_node[ni,'rotation'][ix]
            max_t=max(max_t,float(np.linalg.norm(world[:3,3]-np.array(t)*1000)))
            max_r=max(max_r,float(np.max(abs(Rotation.from_quat(q).as_matrix()-world[:3,:3]))))
    assert max_t<.001 and max_r<1e-5 and len(parts)==len([n for n in doc['nodes'] if 'mesh' in n])
    rec=dict(animation=anim['name'],component_count=len(parts),samples=len(poses),channels=len(anim['channels']),max_readback_translation_error_mm=max_t,max_rotation_matrix_error=max_r)
    (OUT/'validation/preview.json').write_text(json.dumps(rec,indent=2)+'\n')
    print(rec)

if __name__=='__main__':main()
