"""Summarize trial outputs, distinguishing torque opposing the elastic band."""
from pathlib import Path
import json,numpy as np,csv
D=Path(__file__).resolve().parent
trials=json.loads((D/'summary.json').read_text())+json.loads((D/'derated.json').read_text())
with (D/'comparison.csv').open('w') as out:
    writer=csv.writer(out)
    writer.writerow(['case','limit_ratio','seconds','reason','advance_m','lateral_m','alternations','knee_rms_L_Nm','knee_rms_R_Nm','knee_cap_L_pct','knee_cap_R_pct','opposing_peak_L_Nm','opposing_peak_R_Nm','opposing_rms_L_Nm','opposing_rms_R_Nm','any_leg_cap_pct','peak_force_N','peak_assist_Nm'])
    for r in trials:
        a=np.load(D/(r['case']+'.npz'))
        u=np.maximum(a['torque'][:,[3,13]]*np.array([1,-1]),0)
        writer.writerow([r['case'],r['ratio'],r['seconds'],r['reason'],r['dx_m'],r['dy_m'],r['alternations'],*r['knee_rms_Nm'],*r['knee_hit_pct'],*u.max(axis=0),*np.sqrt((u*u).mean(axis=0)),r['any_leg_hit_pct'],r['max_force_N'],r['max_opposing_torque_Nm']])
