"""Compare equal slicer presets using an existing fit_42 face as the reference."""
import sys, json, hashlib, tempfile, subprocess, shutil
from pathlib import Path
D=Path(__file__).resolve().parent
F=D.parent/'face'
sys.path.insert(0,str(F))
import create as C
from create import md, tm, solid, as_mesh, np, disk, slab, REVISIONS, component, fcl
read=lambda f:json.loads(f.read_text())
def save(f,d):f.write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n')
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()

def revolve(y,z,pts):
    return md.CrossSection([np.array(pts,dtype=float)]).revolve(168).translate((y,z,0))

def models():
    meta=read(F/'check.json')
    assert sha(F/'face_one.stl')==meta['sha256']
    ref=solid(tm.load_mesh(F/'face_one.stl')).translate(meta['bed_offset'])
    y=-.16
    z=380.70822
    edge=max(ref.slice(.8).to_polygons(),key=lambda a:np.prod(np.ptp(a,axis=0)))
    outer=md.CrossSection([edge])
    # Limit to rounding the outside corners. The perimeter rib follows the new outline.
    rounded=outer.offset(-5.,quality=96).offset(5.,quality=96).simplify(.015)
    trim=slab(outer.offset(2)-outer.offset(-2.8),6,1.600000023841858)
    smooth_edges=((ref-trim)^slab(rounded,8,-1))+slab(rounded.offset(-1.1)-rounded.offset(-2.55),1.30,1.50)
    # Replace the three tall rings with one shallow beveled ridge. Keep all non-optical geometry.
    clean=ref-disk(y,z,25.2,7,1.600000023841858)
    low=clean+revolve(y,z,[(15.4,1.5),(18.8,1.5),(18.2,2.4),(17.8,2.6),(16.4,2.6),(16,2.4)])
    low+=revolve(y,z,[(0,1.5),(9.6,1.5),(9.1,2.0),(0,2.0)])
    low+=disk(y-3.25,z+3.1,2.4,.5,1.9)
    # Smooth by adding material instead of lowering relief. Same aperture envelope and peak.
    full=clean+revolve(y,z,[(0,1.5),(24.8,1.5),(24.8,2.9),(22.6,4.0),(20.,5.0),(18.4,5.4),(15.65,5.4),(13.,4.6),(10.4,3.55),(9.3,3.4),(0,3.4)])
    return {'rounded':smooth_edges,'low':low,'filled':full},ref,meta

def slice_it(file,engine,defs):
    # Use the same file name in an isolated folder to match the original no-support preset.
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp)
        shutil.copy2(file,p/'face_one.stl')
        shutil.copy2(F/'cut.mjs',p/'cut.mjs')
        obj=json.loads(subprocess.check_output(['node',str(p/'cut.mjs'),str(engine),str(defs),'skin','face_one','grid25']))
        assert obj['sha256']==sha(file) and obj['support_paths']==0
        assert obj['settings']==read(F/'grid25.json')['settings']
        obj['name']=file.stem
        return obj

def verify(mesh,meta):
    # Use the same fit_42 probes with a separate output path.
    saved=C.D
    try:
        C.D=D
        C.check(mesh,meta)
    finally:
        C.D=saved
    face=component(mesh.vertices,mesh.faces)
    bill=tm.load_mesh(REVISIONS/'lower_bill.stl')
    jaw=component(bill.vertices,bill.faces)
    p=read(D.parents[1]/'fit_42/training/model/parameters.json')['joints']['mouth']
    point=np.array(p['anchor_CAD_mm'])
    r=np.linalg.norm((bill.vertices-point)[:,[0,2]],axis=-1).max()
    rows=[]
    for deg in np.linspace(0,30,121):
        xf=tm.transformations.rotation_matrix(np.deg2rad(deg),[0,1,0],point)
        jaw.setTransform(fcl.Transform(xf[:3,:3].copy(),xf[:3,3].copy()))
        gap=fcl.distance(face,jaw,fcl.DistanceRequest(),fcl.DistanceResult())
        rows.append((deg,gap))
    min_gap=min(t[1] for t in rows)
    bound=float(min_gap-r*np.deg2rad(.125))
    assert bound>0
    save(D/'jaw.json',dict(sample_step_deg=.25,max_radius_mm=float(r),min_gap_mm=min_gap,lower_bound_mm=bound,gap_by_angle_mm=rows))

def main(engine,defs):
    variants,ref,meta=models()
    rows={}
    results=D/'stats'
    results.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        for name,part in [('original',ref),*variants.items()]:
            if name=='original':
                f=F/'face_one.stl'
            else:
                assert part.status()==md.Error.NoError and len(part.decompose())==1
                mesh=as_mesh(part)
                origin=mesh.bounds[0].copy()
                mesh.apply_translation(-origin)
                f=D/'face_low.stl' if name=='low' else Path(tmp)/(name+'.stl')
                mesh.export(f)
            mesh=tm.load_mesh(f)
            assert mesh.is_volume and len(mesh.split(only_watertight=False))==1 and solid(mesh).status()==md.Error.NoError,name
            cut=slice_it(f,engine,defs)
            if name=='original':assert abs(cut['mass']-read(F/'grid25.json')['mass'])<.001
            save(results/(name+'.json'),cut)
            gmm=np.pi*(cut['settings']['material_diameter']/2)**2*1.27/1000
            grams={k:l*gmm for k,l in cut['lengths'].items()}
            assert abs(sum(grams.values())-cut['mass'])<.000001
            rows[name]=dict(area_cm2=mesh.area/100,volume_cm3=mesh.volume/1000,mass_g=cut['mass'],
              path_g=grams,apparent_g_cm3=cut['mass']*1000/mesh.volume,dimensions_mm=mesh.extents.tolist())
            print(name,rows[name],flush=True)
            if name=='low':
                mesh.apply_translation(origin)
                over=(solid(mesh)-ref).volume()
                old=ref^slab(md.CrossSection.square((200,100)).translate((-100,340))-md.CrossSection.circle(25.3,160).translate((-.16,380.70822)),10,-1)
                diff=(old-solid(mesh)).volume()
                assert diff<.01,diff
                mesh.apply_transform([[0,0,1,130],[1,0,0,0],[0,1,0,0],[0,0,0,1]])
                verify(mesh,dict(filename=f.name,sha256=sha(f),bed_offset=origin.tolist(),dimensions_mm=rows[name]['dimensions_mm'],
                   com_cad_mm=mesh.center_mass.tolist(),unit_inertia_m2=(mesh.moment_inertia/mesh.volume*1e-6).tolist(),
                   removed_outside_eye_mm3=diff,added_volume_mm3=over))
    save(D/'results.json',rows)
if __name__=='__main__': main(*sys.argv[1:])
