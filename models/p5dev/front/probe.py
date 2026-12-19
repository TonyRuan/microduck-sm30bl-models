from basic import *
import copy
def run(seq,c='prone',hz=5):
 d=copy.copy(initial[c])
 trace=[]
 for ticks,rate,target in seq:
  q=np.array(target,float)
  goal=make(q)if len(q)==5 else q
  U=slew(d,np.tile(goal,(ticks,1)),rate)
  trace.extend(U)
  for j in range(0,len(U),hz):
   z=step(d,U[j:j+hz])
   print(row(d)[1:].round(1),np.r_[z[[0,3,4,6]]].round(1),' '.join(contacts(d)))
 return trace
initial={}
if __name__=='__main__':
 c=sys.argv[1] if len(sys.argv)>1 else 'prone'
 initial[c]=start(c)[0]
 seq=[[25,150,[-48,24,-40,1,23]],[27,160,[-51,4,24,-10,44]],[26,125,[-35,3,26,-48,22]],[12,160,[-50,-28,31,-47,46]],[24,220,[-8,-73,-35,6,-8]],[30,230,st]]
 if len(sys.argv)>2:seq=json.loads(sys.argv[2])
 run(seq,c,5)
