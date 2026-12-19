"""Add external fastener and payload geometry to the optional triangle guard in place.
Rigid mass and moments are already accounted for, so this changes no dynamics.
"""
from joined import *
st=FinalBench()
T=R/'training';g=T/'cad_guard'
meta=read(g/'geometry.json')
parts=meta['components'][:242]
assert parts[-1]['name']==st.names[241]
with np.load(g/'triangles.npz') as npz:
    saved={k:npz[k] for i in range(len(parts)) for k in [f'v{i}',f'f{i}']}
def add(name,m,parent,group=None):
    i=len(parts)
    parts.append(dict(name=name,motion=parent,module=group,corners_mm=trimesh.bounds.corners(m.bounds).tolist()))
    saved[f'v{i}']=np.ascontiguousarray(m.vertices,dtype=float)
    saved[f'f{i}']=np.ascontiguousarray(m.faces,dtype=np.int32)
for ii,k in sorted(st.hand.items()):
    row=order[k-1]
    port=portspec[row['receiver'],row['joint']]
    sh=[pin(1.5,np.array(p),np.array(port['normal']),-4.5,3.5) for p in port['holes']]
    heads=parts[ii]
    assert heads['name'].endswith('_port_heads') and heads['name']==st.names[ii]
    add(heads['name'].replace('_heads','_shanks'),as_mesh(md.Manifold.batch_boolean(sh,md.OpType.Add)),heads['motion'],heads['module'])
for name,parent in [('cargo_and_nuts',None),('tray_bolts',None),('panel_bolts','head_roll')]:
    add(name,as_mesh(st.body(st.names.index(name))),parent)
assert len(parts)==281 and len(set(r['name'] for r in parts))==281
meta['components']=parts
meta['hardware_guard']='Includes port shanks, tray nuts, reference cargo box of 28×58×90 mm, rear tray M3×14 and facial M3×8. Same body and same module pairs are excluded in ordinary guard mode.'
(g/'geometry.json').write_text(json.dumps(meta,indent=2)+'\n')
np.savez_compressed(g/'triangles.npz',**saved)
print(len(parts),'geometries')
