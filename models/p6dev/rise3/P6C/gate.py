from trim import *
def gate(u,x):
 return u+correction(x)
def danger(r):
 # IMU at 0.76s
 return r[0]-.043*r[5]
