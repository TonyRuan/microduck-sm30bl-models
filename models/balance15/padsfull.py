from refine import *
import ast
def task(v):
 s.init(file=path(ast.literal_eval(v['shape'])))
 keys=('t','h','a','n','p','off')
 r=s.quick(sb.params(v));r.update(idx=v['idx'],shape=v['shape'])
 return r
def run():
 select=sorted((v for v in top.load('strips') if v['shape']!='None'),key=lambda r:r['rms']+.009*r['sat']+.18*abs(r['dy'])+1.3*max(0,.321-r['dx'])+.016*max(0,r['vmax']-5.3)+.03*max(0,5.6-r['hgt']))
 with mp.Pool(6) as w:
  y=list(w.imap(task,select[:78]))
 s.write('fullstrips',y)
 show(sorted(y,key=objective),6)
if __name__=='__main__':run()
