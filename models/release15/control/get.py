from produce import *
if __name__=='__main__':
 for i in (20,21,22,13,9):make('test'+str(i)+'.json',pick('s2.json',i))
