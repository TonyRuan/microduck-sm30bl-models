"""Feedback trot source. Velocities are horizontal body x and yaw rate in SI."""
import numpy as np
from math import pi,atan2,sin,cos
SIDE=np.array([1.,-1.,1.,-1.])
FRONT=np.array([1.,1.,-1.,-1.])
DIAG=FRONT*SIDE
L=.092
DZ=0.02
H=L*2*cos(.47)
D=.024*SIDE
X=.154*FRONT
Y=.097*SIDE

class Pilot:
    period=.64
    duty=.60
    lift=.006
    load=1.
    pitch_gain=.0
    roll_gain=.0
    yaw_gain=.15
    x_shift=-.012
    vgain=1.18
    def __init__(self,model):
        self.m=model
        self.start=model.key_ctrl[model.key('stand').id].copy().reshape(4,3)
        self.prev=(0.,0.)
        self.env=0.
        self.phase=0.
        self.g=model.body_mass.sum()*9.80665
    def act(self,data,t,vx,yaw_rate):
        v,w=self.prev
        v+=np.clip(vx-v,-.006,.006)
        w+=np.clip(yaw_rate-w,-.025,.025)
        self.prev=(v,w)
        self.env+=np.clip(float(abs(vx)+abs(yaw_rate)>1e-4)-self.env,-.04,.04)
        amp=self.env
        if amp<1e-6:return self.start.ravel().copy()
        self.phase=(self.phase+.02/self.period)%1.
        # Attitude with respect to gravity, read from the IMU-equivalent body rotation.
        mat=data.xmat[1].reshape(3,3)
        roll=atan2(mat[2,1],mat[2,2]);pitch=-np.arcsin(np.clip(mat[2,0],-1,1))
        wz=data.qvel[5]
        wcmd=w+self.yaw_gain*(w-wz)
        p=(self.phase+.5*(DIAG<0))%1.
        d=self.duty
        u=np.clip((p-d)/(1-d),0,1)
        swing=.5-.5*np.cos(pi*u)
        along=self.period*(d*.5-p+swing)
        x=along*(v*self.vgain-wcmd*Y)+amp*self.x_shift
        y=D+along*wcmd*X
        h=H+DZ-self.lift*amp*np.sin(pi*u)**2+self.roll_gain*roll*Y-self.pitch_gain*pitch*X
        # Inverse kinematics, roll then equal thigh and shank lengths.
        z=np.sqrt(np.maximum(h*h+y*y-D*D,.001))
        sz=z-DZ
        a=np.arccos(np.clip(np.hypot(x,sz)/(2*L),0,1))
        q=np.column_stack((np.arctan2(y,h)-np.arctan2(D,z),np.arctan2(-x,sz)+a,-2*a))
        # Support-force redistribution with a finite double-support interval.
        npad=d-.5
        support=np.clip(np.minimum(p,d-p)/npad,0,1)*2
        delta=self.load*amp*(support-1)
        f0=self.g*.25*(1.-FRONT*.01026/.154)
        u0=self.start-np.array([0,.47,-.94])
        u0[:,0]-=(y*(1+delta)-D)*f0/12
        u0[:,1]+=x*f0*(1+delta)/12
        u0[:,2]+=(-L*np.sin(q[:,1]+q[:,2])*(1+delta)-L*sin(.47))*f0/12
        return (q+u0).ravel()
