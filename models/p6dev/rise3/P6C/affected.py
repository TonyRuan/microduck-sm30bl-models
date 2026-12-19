from run import *
def targeted(out):
 for j in read(out/'summary.json'):
  for i in j['selection']:
   if i['choice']=='rise' and i['t']+90<925:
    z=np.load(out/(j['tag']+'.npz'))
    u=fwd(z['qpos'][(i['t']+90)*20-1,3:7])[0]
    if .055<=u<.070:yield (j['tag'],round(float(u),5))
if __name__=='__main__':
 for suite in ('nominal','fresh','old64','unseen','stalls','wide','dropout','range','revised'):
  out=H/'out'/(suite+'_new')if suite!='revised' else H/'revised/wide_new'
  if (out/'summary.json').exists():print(suite,list(targeted(out)))
