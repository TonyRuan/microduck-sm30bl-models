from support import *
def scan(tag,mods=(),cases=((0,0),(-4,0),(-6,0),(-8,0),(-10,0),(-15,0),(-25,0),(-10,-10),(10,0))):
    d=Duck(mods);out={}
    for n,h in cases:
        rec=evaluate(d,n=n,h=h)
        for i,a in enumerate(rec):
            k=str(n)+'_'+str(h)+'_'+str(i)
            out[k]=a
            print(tag,k,a['contact'],round(a['head_total_N'],2),round(a['peak_nm'],2),round(a['body_pitch_deg'],1),np.round([u['min_peak_nm'] for u in a['equilibrium_compliant']['results']],3),len(a['baseline_cad_hits']),flush=True)
    save(D/(tag+'.json'),dict(mod_sha256=d.modhash,xml_sha256=digest(d.p),joint_order=d.joints,weight_N=d.weight,cases=out))
if __name__=='__main__':
    scan('stock')

