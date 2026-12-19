from produce import *
f=(D/'feedback.py').read_text().replace('self.t=0.; self.vx=0.','self.t=0.; self.vx=0.; self.heading_deg=0.')
f=f.replace('        target=self.ctrl_ref.copy()','''        if len(p)==33:
            # Slowly steer by a bounded side-to-side knee bias in degrees.
            self.heading_deg+=p[31]*(yaw*(180/np.pi)-self.heading_deg)
            raw=p; p=raw[:30].copy()
            p[28]-=np.clip(self.heading_deg*raw[30],-raw[32],raw[32])
        target=self.ctrl_ref.copy()''')
(D/'heading.py').write_text(f)
(D/'probe_heading.py').write_text((D/'probe.py').read_text().replace('from feedback import','from heading import'))
def version(i):
 v=pick('adapt.json',i)
 z=read('stable.json');z['parameters']=v
 z['parameter_names']+=['knee_heading_gain','yaw_filter_alpha','heading_max_trim_deg'];save('heading'+str(i)+'.json',z)
if __name__=='__main__':
 for n in map(int,sys.argv[1:]):version(n)
