from cut import *
from check import check
s=sys.argv[1];obj=Shell(s,38)
for t in ([.3,.34,.365] if s=='L' else [.32,.36,.44]):
 w=obj.generate(t);name='v38_'+str(round(t*100))
 try:obj.export(w,name);check(s,name,1.);check(s,name,.8)
 except Exception as e: print(e)
