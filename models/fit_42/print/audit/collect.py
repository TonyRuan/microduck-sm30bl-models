import csv
import shutil
from pathlib import Path

PACKAGE=Path(__file__).resolve().parents[1]
PROJECT=PACKAGE.parents[1]/"compact_small"

with (PROJECT/'整机BOM.csv').open(encoding='utf-8-sig') as f:
    rows=list(csv.reader(f))
for row in rows[1:]:
    category,part,filename=row[:3]
    if category.endswith('打印件'):
        source=PROJECT/filename
        target=PACKAGE/'STL'/Path(filename).parts[1]/source.name
        if part=='F02_moving_fork':
            source=PACKAGE.parent/'servo/print/F02_moving_fork.stl'
        if part=='trunk':
            source=PROJECT/'walking/hip/trunk_print.stl'
        if (PACKAGE.parent/'revisions/print'/(part+'.stl')).exists():
            source=PACKAGE.parent/'revisions/print'/(part+'.stl')
        target.parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(source,target)
        row[2]=target.relative_to(PACKAGE).as_posix()
    if category=='试配件':
        (PACKAGE/'fit').mkdir(exist_ok=True)
        shutil.copyfile(PROJECT/filename,PACKAGE/'fit/FIT_coupon.stl')
        row[2]='fit/FIT_coupon.stl'
    if category=='可选量规':
        for gauge in (PROJECT/'outputs/joint/fit').glob('*.stl'):
            shutil.copyfile(gauge,PACKAGE/'fit'/gauge.name)
        row[2]='fit/G1_ear_spacing.stl、fit/G2_horn_PCD.stl'
with (PACKAGE/'整机BOM.csv').open('w',encoding='utf-8-sig',newline='') as f:
    csv.writer(f).writerows(rows)
