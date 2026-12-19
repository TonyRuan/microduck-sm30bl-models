"""Relieve each head half for simultaneous yaw and roll, using the actual drive cheek."""
from common import OUT,PLACEMENT,box,fused,M,np,json,tri,trimesh,manifold
from check import motion

# Replay angles at which the previous 1.80 model cleared the combined pose.
# All upstream transformations cancel between the head shell and the drive cheek.
REPLAY=[('head_L',7.4369256662224785,-7.610100687050757),
        ('head_R',-5.769967883990704,10.134008875939136),
        ('head_R',-4.244272231188244,10.32032896021892),
        ('head_R',-8.974840854895078,7.6781303153298275)]

def relative(yaw,roll):
    def h(a,k):
        mat=np.eye(4);mat[:3]=motion(a,k)
        return mat
    return np.linalg.inv(h(yaw,'head_yaw')@h(roll,'head_roll'))[:3]

def apply():
    motor=PLACEMENT['joints']['head_yaw']
    assert motor['moving_motion']=='head_pitch' and PLACEMENT['joints']['head_roll']['parent']=='head_yaw'
    folder=OUT.parent/'joint'
    catalog=json.loads((folder/'joint_parts.json').read_text())['parts']
    drive=manifold(trimesh.load_mesh(folder/catalog['F03_drive_cheek']['mesh'])).transform(np.array(motor['matrix'])[:3])
    thick=drive.minkowski_sum(M.cube((1.18,)*3,True))
    rows=json.loads((OUT/'parts.json').read_text())
    report={}
    for row in rows:
        key=row['part']
        if key not in ('head_L','head_R'):continue
        path=OUT/row['mesh']; shell=manifold(trimesh.load_mesh(path))
        sampled={(yaw,roll) for yaw in (-10,-7,-4,0,4,8) for roll in (-8,-4,0,4,8,11)}
        coords=[(y,r) for k,y,r in REPLAY if k==key];sampled.update(coords)
        pockets=[]
        for y,r in sorted(sampled):
            tool=thick.transform(relative(y,r))
            common=shell^tool
            if common.volume()<.001:continue
            # Crop each cutter just beyond the actual contact patch. This keeps
            # the operation local to the interior wall and preserves service holes.
            lo,hi=np.array(common.bounding_box()).reshape(2,3)
            pockets.append(tool^box(lo-2.,hi+2.))
        result=shell-fused(pockets) if pockets else shell
        solids=sorted(result.decompose(),key=lambda x:-x.volume())
        assert len([s for s in solids if s.volume()>.4])==1,key
        if pockets:
            m=tri(solids[0].simplify(.010));m.vertices=np.asarray(m.vertices,dtype=np.float32);m.merge_vertices()
            m.update_faces(np.all(np.diff(np.sort(m.faces,axis=1),axis=1)!=0,axis=1));m.remove_unreferenced_vertices()
            path_tmp=path.with_suffix('.new.stl');m.export(path_tmp);check=trimesh.load_mesh(path_tmp)
            assert check.is_volume,key
            path_tmp.replace(path)
            row.update(volume_cm3=round(check.volume/1e3,4),center_mass_mm=check.center_mass.tolist(),bounds_mm=check.bounds.tolist())
        final=manifold(trimesh.load_mesh(path));gaps=[]
        for y,r in coords:
            gap=final.min_gap(drive.transform(relative(y,r)),8.)
            gaps.append(dict(yaw_deg=y,roll_deg=r,gap_mm=round(gap,4)))
            assert gap>.45,(key,y,r,gap)
        report[key]=dict(relative_pose_pairs_sampled=len(sampled),local_relief_cm3=round((shell.volume()-final.volume())/1000,4),replay_gaps=gaps)
    (OUT/'parts.json').write_text(json.dumps(rows,indent=2)+'\n')
    (OUT/'combined_head_check.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report,flush=True)

if __name__=='__main__':apply()
