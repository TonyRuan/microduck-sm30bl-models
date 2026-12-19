from headstock import *
import inspect
def run(s):
 label='volume'
 # Reuse the previous matched load-node solver. The changed design domain is isolated here.
 f=inspect.getsource(solve.start).replace('out=D/label','out=U/label').replace('m=get(s,label)','m=blank(s)').replace('obj=simp.Opt(s,frac)','obj=simp.Opt(s,frac,3.40)')
 ns=dict(vars(solve),U=U,protect=lock,blank=blank)
 exec(f,ns);ns['start'](s,label,.64)
if __name__=='__main__':run(sys.argv[1])
