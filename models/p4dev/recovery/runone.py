from validate_recovery import *
def one(arg):
 c,wt=arg
 q=run(c,battery_g=wt,savepath=ROOT/'results'/f'{c}.npz'if wt==235 else None)
 print(c,wt,q['phase'],q['hold_s'],q['stance_last_second'],q['mechanical_limit_joint'],round(q['mechanical_limit_over_deg'],4),round(q['maximum_abs_rad_s'],1),round(q['saturated_ms']),round(q['peak_ground_N']),np.round(q['peak_5ms_rail_LR_N'],1),np.round(q['angle_range_deg']['neck_pitch'],1),flush=True)
 return q
if __name__=='__main__':
 with Pool(3)as p:o=p.map(one,[(c,w)for w in [235,200,300]for c in ['ff','fb','back','prone']])
 save(ROOT/'r1.json',o)
