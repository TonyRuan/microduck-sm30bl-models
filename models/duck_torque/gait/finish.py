from shortlist import *
from itertools import product
def finish():
    p0=read(D/'fine0.json')['parameters']
    items=[]
    for k,(gain,knee) in enumerate(product([.08,.16,.24,.32,.4,.5],[-.24,-.32,-.4,-.48,-.56,-.64])):
        p=p0.copy()+[0.,0.,knee,0.];p[21]=gain
        items.append(('align',k,p,10))
    pairs=run(items,20,9,'align')
    for a,b in pairs[:8]:
        print(a['parameters'][21],a['parameters'][28],a['x'],a['y'],a['yaw'],a['step'],max(a['sat']),b['x'],b['y'],b['yaw'],max(b['sat']))
if __name__=='__main__':finish()
