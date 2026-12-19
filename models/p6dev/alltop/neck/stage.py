"""Standalone staging of unconstrained-carrier variant, without changing current print files."""
from report import *
import inspect
def stage():
 k='head_carrier';tag='o49'
 stage=D/'opened';(stage/'print').mkdir(exist_ok=True)
 text=inspect.getsource(single)
 text=text.replace("target=D/'print'/raw.name","target=stage/'print'/raw.name")
 text=text.replace("D/'datum.json'","stage/'datum.json'").replace("path(k,'bed')","path(k,'bed_open')").replace("['bed']","['bed_open']")
 text=text.replace("'spectral'","'opened'").replace("gross(k).volume","fromnpz(stage/'gross.npz').volume")
 work=dict(globals(),stage=stage);exec(text,work)
 r=work['single'](k,tag);r['print_to_assembly']=read(stage/'datum.json')[k]['print_to_assembly']
 r['restored']=read(D/'carrier_space.json')['retained'][tag]
 r['restored_units']='historical 1 mm lightening-pocket centres'
 save(stage/'summary.json',{k:r})
if __name__=='__main__':stage()
