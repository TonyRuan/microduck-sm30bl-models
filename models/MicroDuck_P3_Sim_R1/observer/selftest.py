"""Synthetic, non-device data only. Includes deliberately inverted feedback."""
import csv,json,math,random,subprocess,sys,tempfile
from pathlib import Path
D=Path(__file__).resolve().parent
def make(path,sign):
    r=random.Random(5107)
    y=1.2
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f)
        w.writerow(['source','time_ms','target_deg','actual_deg','voltage_V'])
        for i,target in enumerate([0.,3.,-3.,3.,-2.,2.,-3.,0.]):
            start=y
            for j in range(100):
                t=j*4
                y=start+(1.2+sign*.98*target-start)*(1-math.exp(-max(0,t-12)/32))
                w.writerow(['SYNTHETIC_ONLY',400*i+t,target,round(y+r.gauss(0,.004),5),round(7.4+r.gauss(0,.025),3)])
def run(path,sign):
    make(path,sign)
    raw=subprocess.check_output([sys.executable,str(D/'identify.py'),str(path)])
    a=json.loads(raw)
    assert a['accepted']==7 and a['feedback_sign_relative_to_command']==sign
    assert abs(a['offset_deg']-1.2)<.08
    for k,x,t in [('gain',sign*.98,.01),('delay_fit_ms',12.,1.),('tau_ms',32.,1.)]:
        assert abs(a['summary'][k]['median']-x)<t
    print('SYNTHETIC',sign,*(round(a['summary'][k]['median'],4) for k in ['gain','delay_fit_ms','tau_ms']))
    return raw
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as d:
        run(Path(d)/'synthetic.csv',1)
        run(Path(d)/'synthetic.csv',-1)
