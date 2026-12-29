"""核对通用轮组局部坐标下每种轮圈的卡钳间隙。转向时两者一起随转向节运动。"""
from pathlib import Path
import json
from assembly_check import rotating_test
import carglb

def inspect():
    root=Path('Models/Wheels')
    meta=json.loads((root/'wheels.json').read_text())
    calipers={end:carglb.read(root/f) for end,f in zip(('F','R'),meta['caliper'])}
    results={}
    for name in meta['styles']:
        wheel=carglb.read(root/(name+'.glb'))
        results[name]={end:rotating_test(wheel,c) for end,c in calipers.items()}
    total=sum(bool(data['contacts']) for row in results.values() for data in row.values())
    gap=min(data['sampled_caliper_clearance_mm'] for row in results.values() for data in row.values())
    out=Path('stage3/验收/通用轮组.json')
    out.parent.mkdir(parents=True,exist_ok=True)
    summary=dict(styles=len(results),colliding_pairs=total,min_sample_mm=gap,
        note='按后备轮组的标准半径和胎宽在每 5 度的姿态检测。装车缩放会改变毫米距离。')
    out.write_text(json.dumps(dict(summary=summary,results=results),ensure_ascii=False,indent=2)+'\n')
    print(summary)
    if total:raise ValueError('存在轮圈与卡钳干涉')
if __name__=='__main__':inspect()
