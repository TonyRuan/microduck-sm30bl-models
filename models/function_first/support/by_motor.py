from support import *
def balance(s,report,tol_mm=.05,mus=(0.,.3,.6),split=False):
    """Minimize the maximum absolute holding torque, allowing a small compliant contact band."""
    R=s.rot;d=s.d;m=s.m
    allp=[];allnames=[];allnodes=[]
    for i,v in enumerate(s.clouds):
        j=s.node[i]
        pts=s.transform(v,j)@R.T+s.offset
        assert pts[:,2].min()>-1e-5
        sl=pts[pts[:,2]<tol_mm]
        if not len(sl):continue
        if len(sl)>=4:
            try:sl=sl[ConvexHull(sl[:,:2]).vertices]
            except Exception:pass
        for v in sl:
            allp.append(v.copy());allnames.append(s.names[i]);allnodes.append(j)
    xyz=np.array(allp);xyz[:,2]=0.
    jac=[]
    for x,j in zip(xyz,allnodes):
        J=np.zeros((3,m.nv))
        mj.mj_jac(m,d,J,None,x*.001,int(j+1));jac.append(J)
    rows=[]
    for mu in mus:
        theta=np.arange(16)*np.pi/8 if mu else np.zeros(1)
        rays=np.stack([mu*np.cos(theta),mu*np.sin(theta),np.ones_like(theta)],axis=1)
        B=np.reshape(rays@np.stack(jac),(-1,m.nv)).T
        N=B.shape[1];obj=np.r_[np.zeros(N),1.]
        eq=np.column_stack([B[:6],np.zeros(6)])
        le=np.column_stack([np.vstack([B[6:],-B[6:]]),-np.tile(s.ctrl_limits/.980665,2)])
        rhs=np.r_[s.bias[6:],-s.bias[6:]]
        if split:
            for key in ['guard','belly','trunk','foot']:
                mask=np.array([key==name or (key=='foot' and name.endswith('_foot')) for name in allnames])
                if not np.any(mask):continue
                left=mask & (((np.array(allp)-s.offset)@R)[:,1]>0)
                for child in (left,mask&~left):
                    v=np.repeat(.4*mask-child.astype(float),len(rays))
                    le=np.vstack([le,np.r_[v,0.]])
                    rhs=np.r_[rhs,0.]
        sol=linprog(obj,A_ub=le,b_ub=rhs,A_eq=eq,b_eq=s.bias[:6],bounds=(0,None),method='highs')
        if split and not sol.success:
            rows.append(dict(mu=mu,min_peak_nm=None,contacts=[]))
            continue
        assert sol.success,sol.message
        tor=s.bias-B@sol.x[:-1]
        assert max(abs(tor[:6]))<1e-6
        forces=sol.x[:-1].reshape(len(xyz),-1)@rays
        contacts=[]
        for i,F in enumerate(forces):
            if F[2]>1e-6:contacts.append(dict(name=allnames[i],xyz_mm=xyz[i],force_N=F))
        rows.append(dict(mu=mu,min_peak_nm=sol.fun,peak_axis=s.joints[np.argmax(np.abs(tor[6:])/s.ctrl_limits)],motor_Nm=tor[6:]*.980665/s.ctrl_limits,
                         joint_Nm=tor[6:],contacts=contacts,root_residual=float(max(abs(tor[:6])))))
    return dict(tol_mm=tol_mm,point_count=len(allnames),results=rows)
