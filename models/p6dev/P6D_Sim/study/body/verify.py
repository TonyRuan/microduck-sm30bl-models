"""Normal visibility of the 40 × 43 × 79 mm pack behind the rack and spine.
Tests the exact projected polygons in assembly coordinates, plus 0.4 mm sample rays.
The projection only counts triangles entirely between a window and the pack.
"""
import shapely as shp
from cover import *
def shadow(side,style):
    m=tm.util.concatenate([tm.load(P/f'P6C/P6/simulation/assets/{k}.stl') for k in ('rear_tray','trunk')])
    if side=='R':m.apply_scale([1,-1,1])
    pack=np.array([[-85.5,0.,130.5],[-45.5,21.5,209.5]])
    result=protection(side,style)
    indexed=enumerate(zip(windows(style),[2,2,0,1,1]))
    for h,(w,i) in indexed:
        j,k=[q for q in range(3) if q!=i]
        shape=MultiPoint(w.vertices[:,[j,k]]).convex_hull
        area=shape.intersection(shp.box(*pack[:,[j,k]].ravel()))
        result[h]['overlap_pack_mm2']=area.area
        if area.area<=0:
            result[h]['unshielded_mm2']=0
            continue
        tri=m.triangles
        # Include only triangle faces on the pack-facing side of the aperture.
        ok=(tri[:,:,i].min(1)>pack[1,i])&(tri[:,:,i].max(1)<(w.bounds[0,i] if i==2 else 30 if i==0 else 48))
        tri=tri[ok][:,:,[j,k]]
        r=shp.polygons(tri)
        poly=shp.union_all(r[(shp.area(r)>1e-8)&shp.intersects(r,area)])
        result[h]['unshielded_mm2']=area.difference(poly).area
    return result
if __name__=='__main__':
    out={}
    for style in ('guarded','open'):
        out[style]={}
        for side in ['L','R']:
            a=shadow(side,style)
            print(style,side,a)
            out[style][side]=a
    (D/'battery_visibility.json').write_text(json.dumps(out,indent=2)+'\n')
