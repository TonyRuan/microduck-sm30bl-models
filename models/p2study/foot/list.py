from scan import *
def rank():
 y=[json.loads(i)for i in open('phase3.jsonl')];print(len(y))
 for p in sorted(y,key=lambda k:k['sat'] if k['sec']==20 else 10-k['sec']*.01)[:25]:print(p['p'],*[round(p[k],3)for k in 'sec dx dy slip sat ank aa ap rms p99 peak_speed lift low alternations'.split()])
if __name__=='__main__':rank()
