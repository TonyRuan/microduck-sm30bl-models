from getupbench import *
sim=THIS.parent/'MicroDuck_SM30BL_P4'/'simulation'
outdir=THIS/'results'
outdir.mkdir(exist_ok=True)
def current(case):
 m=mj.MjModel.from_xml_path(str(sim/'trainer.xml'))
 z=assess(m,morph.ref,np.array(read(morph.V/'tuned.json')['parameters']),case,savepath=outdir/f'{case}.npz',sec=9.)
 print(z,flush=True)
if __name__=='__main__':
 with Pool(3)as p:p.map(current,['ff','fb','prone','back','fl','fr'])
