from shortlist import *
if __name__=='__main__':
    items=[]
    original=read(D/'fine0.json')['parameters']
    for axis in range(4):
        for i,v in enumerate([-.8,-.4,-.2,0,.2,.4,.8]):
            p=original.copy()+[0.]*4;p[21]=.12
            p[26+axis]=v
            items.append(('trim'+str(axis),i,p,10))
    pairs=run(items,8,6,'trim')
    for group in sorted(pairs,key=lambda t:t[0]['id']):
        r,w=group
        print(r['id'],r['x'],r['y'],r['yaw'],min(r['margin']),max(r['sat']),w['x'],w['y'],w['yaw'],min(w['margin']),max(w['sat']),flush=True)
