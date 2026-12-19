from shortlist import *
def probe():
    items=[]
    base=read(D/'fine0.json')['parameters']
    for i,angle in enumerate(np.linspace(-.12,.56,18)):
        p=base.copy();p[21]=float(angle)
        items.append(('p21',i,p,10))
    pairs=run(items,14,5,'yaw')
    for group in sorted(pairs,key=lambda t:t[0]['parameters'][21]):
        for r in group:
            print(round(r['parameters'][21],2),r['ratio'],round(r['cost'],1),r['x'],r['y'],r['yaw'],min(r['margin']),max(r['sat']),flush=True)
if __name__=='__main__':probe()
