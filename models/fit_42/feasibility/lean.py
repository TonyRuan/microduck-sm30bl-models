"""Both feet remain flat. Change trunk tilt at ankles alone, then add sagittal crouch."""
from poses import pose,d,D,json,np,names
from stance import extent
answers=[]
for k in (0,10,20,30):
    for lean in range(0,17):
        r=pose(k/2,k,lean=lean)
        r['back_lean_deg']=lean
        r['bend_deg']=k
        r['height_width_depth_mm']=extent(d).round(3).tolist()
        answers.append(r)
        if k==0 and lean%2==0 or k>0 and lean in (10,12,14):
            print(k, lean,np.round(r['height_width_depth_mm'],1),round(r['com_mm'][0],1), np.round(np.array(r['hold_Nm'])[[2,3,4,5,13]],3),r['within_torque'],r['support_polygon'],r['within_walk_box'],r['cad_hit'][:1])
(D/'lean.json').write_text(json.dumps({'order':names,'tests':answers},indent=2)+'\n')
