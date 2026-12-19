"""Preserve the leg target on terminal failure. Limit head/neck command error."""
import numpy as np
def relaxed(base,measured,low,high):
 u=base.copy()
 u[5:10]=measured[5:10]+np.clip(base[5:10]-measured[5:10],-np.deg2rad(1.5),np.deg2rad(1.5))
 return np.clip(u,low,high)
