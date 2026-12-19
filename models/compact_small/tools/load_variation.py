"""Check standing and demonstrated motions when cargo placement and fastening mass vary."""
import json
import numpy as np
from actions import OUT,read,model,patches,planted,stats


def main():
    layout=read(OUT/'frame/placement.json');parts=read(OUT/'assembly/parts.json')
    j=layout['joints'];feet=patches(parts)
    stance=read(OUT/'validation/stance.json')['selected_angle_deg']
    actions=read(OUT/'validation/actions.json')['actions']
    config=[('nominal',250,14,0),('higher_hardware',250,20,0),('forward_cargo',250,14,10),('forward_heavier_hardware',250,20,10),('no_electronics',0,14,0)]
    cases={}
    for id,grams,fasteners,dx in config:
        results={}
        for motor,g,rated in [('A2',102,.980665),('A1_limited',96,.784532)]:
            weights=model(parts,layout,g,grams,fasteners,dx)
            values={}
            for action,points in [('静站',[{'q_deg':{'left_ankle':stance,'right_ankle':-stance}}])]+[(k,a['records']) for k,a in actions.items()]:
                # Adjacent frames duplicate portions of the same parametric curve on the return stroke.
                qs={tuple(sorted(r['q_deg'].items())):r['q_deg'] for r in points}
                r=[stats(weights,j,planted(j,q),feet) for q in qs.values()]
                values[action]=dict(min_margin_mm=round(min(float(s['margin_mm']) for s in r),3),max_rated_fraction=round(max(s['peak_hold_Nm'] or 0 for s in r)/rated,4) if all(s['peak_hold_Nm'] is not None for s in r) else None)
            results[motor]=dict(mass_kg=sum(it.mass_g for it in weights)/1000,actions=values)
        cases[id]=dict(cargo_g=grams,fastener_allowance_g_per_motor=fasteners,cargo_com_shift_forward_mm=dx,servos=results)
    (OUT/'validation/load_variation.json').write_text(json.dumps(cases,ensure_ascii=False,indent=2)+'\n')
    for k,v in cases.items():
        values=v['servos']['A1_limited']['actions']
        print(k,values['静站'],max((r['max_rated_fraction'] or 0) for r in values.values()),flush=True)


if __name__=='__main__':main()
