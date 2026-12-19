from league import *
if __name__=='__main__':
 names=[]
 for k in ['g00','g61','g90','g91','g110','g111','g120','g121']:
  if all(read(BASE/(z+'.json'))!=read(BASE/(k+'.json'))for z in names):names.append(k)
 run(names,[('b10',a,b) for a,b in [(0,1.),(5,1.),(10,1.),(0,.85),(5,.90)]],'long',60)
