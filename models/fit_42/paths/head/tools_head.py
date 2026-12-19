"""Head carrier and gimbal insertion audit, retaining plug and fastener envelopes."""
import json,sys
from pathlib import Path
from collections import Counter
import numpy as np,trimesh as tm,manifold3d as md,fcl
HERE=Path(__file__).resolve().parent
FIT=HERE.parents[1]
REVISIONS=FIT/'revisions'
PREV=FIT.parent/'review_42/revisions'
AUDIT=FIT/'print/audit'
sys.path.insert(0,str(AUDIT))
from join import gather,clashes
from bolt_access import ports,component,read
from penetration import BooleanStation
from open_heads import solid,as_mesh,pin,transform_for
ORDERS=read(PREV.parent/'print/audit/order.json')
TRIALS={v['seq']:v for v in read(PREV.parent/'print/audit/routes.json')}
