from extract import *
def face():
    k='face';b,o,t,r=plan(k)
    field,org,h=shoal(k)
    v=np.argwhere(field<.97)
    pts=org+v*h
    for q in ([3.6,10.,.8],[136.4,10.,.8]):
        d=np.linalg.norm(pts-q,axis=1)
        f=tuple(v.T)
        field[f]=np.maximum(field[f],np.clip((11.-d)/3.,0.,1.))
    field=nd.gaussian_filter(field,.37)
    for t0 in (.35,.39,.43,.47,.5):
        candidate(k,t0,1.7,t,b,(field,org,h),D/'trials'/('face'+str(int(round(t0*100)))))
if __name__=='__main__':face()
