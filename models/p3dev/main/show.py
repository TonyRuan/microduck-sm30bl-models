from init import *
a=read(D/'p3pick.json')
for k in dict.fromkeys([z['profile'] for z in a]):
 print(k,*[(round(z['rms'],3),round(z['sat'],3),round(z['dy'],3),z['alternations'] if z['sec']==20 else '-'+str(round(z['sec'],1)))for z in a if z['profile']==k])
