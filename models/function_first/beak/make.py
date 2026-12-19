from base import *
from hashlib import sha256
layout=read(ROOT/'compact_small/outputs/frame/placement.json')['links']['head_carrier']['ports'][0]
holes=np.array(layout['holes'])
z=holes[0,2]-3.5
top=z-12
bottom=top-15
cx,cy,_=layout['center']
def cyl(x,y,a,b,r):return M.cylinder(b-a,r,r,64).translate((x,y,a))
def add(items):return M.batch_boolean(items,md.OpType.Add)
def make():
    root=box((cx-11,cy-12,bottom),(cx+12,cy+12,top))
    beam=box((cx-6.5,-26,bottom),(cx+6.5,26,top))
    ux=cx+11
    for s in (-1,1):
        beam+=(box((cx-6.5,24,bottom),(cx+6.5,26,top))+box((ux-6.5,44,bottom),(ux+6.5,46,top))).hull().scale((1,s,1))
        beam+=box((ux-6.5,44,bottom),(ux+6.5,87,top)).scale((1,s,1))
        beam+=cyl(ux,s*87,bottom,top,6.5)
        rail=box((ux,-5,bottom),(147,5,top))
        toe=M.cylinder(10,8,8,64).rotate((90,0,0)).translate((147,5,320))
        # tapered shoulder around the corner at the mouth hinge
        fillet=(box((ux-3,-21,bottom),(ux+6,2,top))+box((ux+1,-5,bottom),(ux+24,4,top))).hull()
        beam+=(rail+toe+fillet).scale((1,s,1)).translate((0,87*s,0))
    brace=beam+root
    for x,y,_ in holes:
        brace-=cyl(x,y,bottom-1,top+1,1.72)
    # Remove material outside the swept space of the cylindrical spacers.
    shell=solid(mesh('head_R'))
    for x,y,_ in holes:
        shell-=cyl(x,y,325,333,3.6)
    sleeves=add([cyl(x,y,top,z,2.75)-cyl(x,y,top-1,z+1,1.6) for x,y,_ in holes])
    bolts=add([cyl(x,y,bottom,bottom+35,1.5)+cyl(x,y,bottom-1.65,bottom,2.85) for x,y,_ in holes])
    return dict(guard=brace,head_R=shell,spacers=sleeves,bolts=bolts)
if __name__=='__main__':
    out={}
    for k,r in make().items():
        m=to_mesh(r);dst=D/'cad'/f'{k}.stl';m.export(dst);m=tr.load_mesh(dst)
        n=len(m.split(only_watertight=False));print(k,m.is_volume,n,m.volume,m.bounds)
        row=dict(volume_mm3=m.volume,components=n,closed=m.is_volume,com_mm=m.center_mass.tolist(),sha256=sha256(dst.read_bytes()).hexdigest())
        if k in ['guard','head_R']:
            X=np.eye(4) if k=='guard' else np.array(read(A/'head/validation.json')[k]['assembly_to_print'])
            m.apply_transform(X); X[:3,3]-=m.bounds[0]; m.apply_translation(-m.bounds[0])
            dest=D/'print'/f'{k}.stl';m.export(dest);m=tr.load_mesh(dest)
            print('print',m.is_volume,m.body_count,m.extents)
            row.update(transform=X.tolist(),print_sha256=sha256(dest.read_bytes()).hexdigest(),print_volume=m.is_volume)
        out[k]=row
    (D/'stats/mesh.json').write_text(json.dumps(out,indent=2))
