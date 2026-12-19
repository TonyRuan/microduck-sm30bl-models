from extract import *
if __name__=='__main__':
 k='lower_bill';b,o,t,r=plan(k)
 f,org,h=shoal(k)
 f=nd.gaussian_filter(f,1.15)
 for a in (.44,.48,.52,.56,.6):
    candidate(k,a,1.1,t,b,(f,org,h),D/'trials'/('bill'+str(round(a*100))))
