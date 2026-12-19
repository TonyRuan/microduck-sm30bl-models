"""Package sampled, statically screened joint motions as a portable glTF animation."""
import json
import struct

import numpy as np
from scipy.spatial.transform import Rotation
from reference import OUT


def export(parts,joints,poses,path):
    from actions import planted
    raw=(OUT/'assembly/MicroDuck_SM30BL_Small.glb').read_bytes()
    js,kind=struct.unpack_from('<I4s',raw,12)
    assert kind==b'JSON'
    doc=json.loads(raw[20:20+js]);length,kind=struct.unpack_from('<I4s',raw,20+js)
    assert kind==b'BIN\x00'
    binary=bytearray(raw[28+js:28+js+doc['buffers'][0]['byteLength']])
    def accessor(values,fmt):
        arr=np.asarray(values,dtype='<f4')
        offset=len(binary)
        binary.extend(arr.tobytes())
        view=len(doc['bufferViews'])
        doc['bufferViews'].append(dict(buffer=0,byteOffset=offset,byteLength=arr.nbytes))
        shape=arr.reshape(len(arr),-1)
        doc['accessors'].append(dict(bufferView=view,componentType=5126,count=len(arr),type=fmt,min=shape.min(0).tolist(),max=shape.max(0).tolist()))
        return len(doc['accessors'])-1
    times=accessor(np.arange(len(poses))/14.,'SCALAR')
    samplers=[];channels=[]
    m2g=np.array([[1.,0,0,0],[0,0,1.,0],[0,-1.,0,0],[0,0,0,1]])
    world=[planted(joints,pose) for pose in poses]
    partmap={p['name']:p for p in parts}
    for ix,node in enumerate(doc['nodes']):
        if node.get('name') not in partmap:continue
        p=partmap[node['name']]
        seq=np.stack([m2g@maps[p['motion']]@p['matrix'] for maps in world])
        rotations=Rotation.from_matrix(seq[:,:3,:3]).as_quat()
        for k in range(1,len(rotations)):
            if rotations[k]@rotations[k-1]<0:rotations[k]*=-1
        trs={'translation':seq[:,:3,3]*.001,'rotation':rotations}
        node.pop('matrix',None);node['scale']=[.001]*3
        for key,values in trs.items():
            node[key]=values[0].tolist()
            if np.ptp(values,axis=0).max()<1.e-9:continue
            val=accessor(values,'VEC3' if key=='translation' else 'VEC4')
            channels.append(dict(sampler=len(samplers),target=dict(node=ix,path=key)))
            samplers.append(dict(input=times,output=val,interpolation='LINEAR'))
    doc['animations']=[dict(name='Double support and head movements',samplers=samplers,channels=channels)]
    doc['buffers'][0]['byteLength']=len(binary)
    desc=json.dumps(doc,separators=(',',':'),ensure_ascii=True).encode('utf8')
    desc+=b' '*(-len(desc)%4);binary.extend(b'\0'*(-len(binary)%4))
    buflen=28+len(desc)+len(binary)
    path.write_bytes(struct.pack('<4sIII4s',b'glTF',2,buflen,len(desc),b'JSON')+desc+struct.pack('<I4s',len(binary),b'BIN\x00')+binary)
    assert channels and path.stat().st_size==buflen
