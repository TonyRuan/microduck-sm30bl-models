"""Make trunk interfaces accessible to the screw itself and the hex key."""
import shutil
import hashlib
import json
from pathlib import Path
import numpy as np
from open_heads import inspect,REVISIONS
import open_heads

if __name__=='__main__':
    original=REVISIONS/'trunk.stl'
    archived=REVISIONS/'trunk_before_ports.stl'
    if not archived.exists():
        shutil.copy2(original,archived)
    current=REVISIONS/'trunk.json'
    report=json.loads(current.read_text())
    result=inspect('trunk',True,reference=archived)
    report['access_check']=result
    report['initial_relief_volume_mm3']=report.get('initial_relief_volume_mm3',report['new_volume_mm3'])
    report['new_volume_mm3']=result['updated_volume_mm3']
    report['reduction_percent']=100*(1-report['new_volume_mm3']/report['stock_volume_mm3'])
    report['sha256']=hashlib.sha256(original.read_bytes()).hexdigest()
    from verify import transform_for
    import trimesh
    tf=transform_for('frame','trunk')
    mesh=trimesh.load_mesh(original);mesh.apply_transform(tf)
    tf[:3,3]-=mesh.bounds[0]
    report['local_to_print']=tf.tolist()
    current.write_text(json.dumps(report,indent=2)+'\n')
