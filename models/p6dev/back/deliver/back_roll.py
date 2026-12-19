"""Bare SM30BL P6. Transfer only, 50 Hz, radians. No hardware interface."""
from pathlib import Path
import numpy as np

class Controller:
    """Apply after a settled supine landing. Hand off using the live d when done."""
    def __init__(self, m):
        self.reference = m.key_ctrl[0].copy()
        self.commands = np.load(Path(__file__).with_name("back_roll.npy"), allow_pickle=False)
        self.done = self.failed = False
        self.phase = "idle"

    def reset(self, d):
        self.tick = 0
        self.done = self.failed = False
        self.phase = "lever"

    def act(self, d):
        if self.phase == "idle":
            self.reset(d)
        if self.tick < len(self.commands):
            self.phase = ("lever" if self.tick<22 else "swing" if self.tick<55
                          else "catch" if self.tick<80 else "settle")
            self.tick += 1
            return self.commands[self.tick-1].copy()
        if not (self.done or self.failed):
            w,x,y,z = d.qpos[3:7]
            a,b,c = 2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)
            self.done = bool(a < -.90 and abs(b)<.045 and abs(c-.35)<.045
                             and np.linalg.norm(d.qvel)<.12)
            self.failed = not self.done
            self.phase = "ready" if self.done else "outside"
        return self.reference.copy()
