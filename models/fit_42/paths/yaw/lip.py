"""Stage the minimal trim of a right-bridge tip connected by a 0.033 mm² triangular neck."""
from common import *
from publish import verify
from open_heads import as_mesh
key='right_yaw_roll';f=key+'.stl'
def cut(mesh):
 source=solid(mesh)
 result=source-md.Manifold.sphere(.5,18).translate([25.33068339,-36.55315272,170.73512777])
 parts=sorted(result.decompose(),key=lambda m:-m.volume())
 assert len(parts)==2 and abs(parts[1].volume()-216.628)<.03
 return parts
def stage():
 m=verify(D/'before_lip'/f);primary,lip=cut(m)
 dst=D/'before_clearance'
 result=as_mesh(primary)
 result.export(dst/f)
 result=verify(dst/f)
 T=transform_for('frame',key);result.apply_transform(T);T[:3,3]-=result.bounds[0];result.apply_translation(-result.bounds[0])
 result.export(dst/('print_'+f));verify(dst/('print_'+f))
 old=solid(m);new=solid(verify(dst/f));delta=old-new
 info=dict(old_sha256=hashfile(D/'before_lip'/f),new_sha256=hashfile(dst/f),volume_before_mm3=old.volume(),volume_after_mm3=new.volume(),net_removed_mm3=delta.volume(),numerical_excess_mm3=abs((new-old).volume()),
           removed_component_mm3=lip.volume(),removed_component_box=lip.bounding_box(),pads=[])
 for rec,p in ports():
    if rec!=key:continue
    for i,h in enumerate(p['holes']):
        v=delta^pin(3.4,np.array(h),np.array(p['normal']),.001,3.49)
        info['pads'].append(v.volume())
 print(info,flush=True);out('before_clearance/lip.json',info)
if __name__=='__main__':stage()
