"""Compare the same independent ranges and the same seeded full-body poses."""
import json
from reference import OUT,ROOT

def main():
    baseline=json.loads((ROOT/'compact_small/reference/上一版数字验证.json').read_text())
    result=json.loads((OUT/'frame/motion-check.json').read_text())
    axes={}
    for n,ends in result['isolated'].items():
        old=baseline['ranges'][n]
        new=[ends[str(s)]['last_clear_test_deg'] for s in [-1,1]]
        misses=[max(0,new[0]-old[0]),max(0,old[1]-new[1])]
        axes[n]=dict(previous_deg=old,smaller_deg=new,lost_negative_positive_deg=misses)
    lower=[n for n,r in axes.items() if any(r['lost_negative_positive_deg'])]
    comparison={k:dict(previous_collisions=baseline['combined'][k]['count'],smaller_collisions=v['count'],n=v['tested']) for k,v in result['combined'].items()}
    doc=dict(all_previous_single_axis_intervals_covered=not lower,regressions=lower,axes=axes,same_seed_combined_poses=comparison,
             note='Rigid mechanical samples at 1° resolution and four joint-space amplitudes; a zero collision count among sampled poses is not a guarantee for every combination or unit.')
    (OUT/'validation/上一版与缩小版行程.json').write_text(json.dumps(doc,ensure_ascii=False,indent=2)+'\n')
    print('Single-axis range losses:',[(k,axes[k]) for k in lower], 'multi',comparison,flush=True)

if __name__=='__main__':main()
