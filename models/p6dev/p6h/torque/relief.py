"""Position-only load relief after controller declares terminal failure."""
import numpy as np
def relaxed(prev,measured,low,high):
 # Yield 25% of remaining target error per 20 ms control step,
 # limited to a target change of 3 degrees per step. No edits to actuator limits.
 slew=np.deg2rad(3.)
 return np.clip(prev+np.clip(.25*(measured-prev),-slew,slew),low,high)
