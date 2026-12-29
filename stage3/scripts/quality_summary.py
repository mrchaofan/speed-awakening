"""只读汇总已生成的车辆 QA 报告。运行 python stage3/scripts/quality_summary.py --strict。"""
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
QA = ROOT / 'stage3/验收'
MODELS = ROOT / 'Models'
PANELS = set('Body Hood Trunk DoorL DoorR DoorRL DoorRR FenderL FenderR SkirtL SkirtR '
             'BumperF BumperR FuelDoor FuelDoorL FuelDoorR'.split())
MESH_ERRORS = ('degenerate', 'invalid_normals', 'wrong_hemisphere')
BAD_REPORT = (OSError, KeyError, IndexError, TypeError, ValueError, AttributeError)


def load(path):
    return json.loads(path.read_text(encoding='utf-8'))


def summarize_car(car, glb, issues):
    folder = MODELS / 'Cars' / car
    spec = load(folder / 'car.json')
    parts = {p['name']: p for p in spec['parts']}
    files = {name: p['file'] for name, p in parts.items()}
    for w in spec['wheels']:
        files['Wheel_' + w['axle']] = w['file']
        files['Caliper_' + w['axle']] = w['caliper']
    stamp = max((folder / f).stat().st_mtime_ns for f in files.values())
    assemblies = [MODELS / 'Assemblies' / (car + suffix + '.glb') for suffix in ('', '_LOD1', '_LOD2')]
    assembled = max(path.stat().st_mtime_ns for path in assemblies)

    def require(ok, item):
        if not ok:
            issues['blockers'].append(f'{car} {item}')

    def report(group, suffix=''):
        path = QA / group / (car + suffix + '.json')
        data = load(path)
        require(data.get('id', car) == car, f'{group} 车型标识不符')
        when = max(stamp, assembled) if group in ('Blender', 'LOD') else stamp
        if path.stat().st_mtime_ns < when:
            issues['older_than_model'].append(str(path.relative_to(QA)))
        return data

    inv, motion, wheels, mounts = [report('装配', '_' + n) for n in ('parts', 'motion', 'wheels', 'mounts')]
    surface, seams, views, front, lod, blender = map(report, ['曲面', '板缝', '四视', '前围', 'LOD', 'Blender'])
    require(spec['id'] == car and len(parts) == len(spec['parts']), '车型标识或零件名重复')
    require(not inv['unlisted'] and set(files) == set(inv['parts']) and len(files) == inv['glb_files'],
            '装配报告与零件清单不符')
    require(set(files.values()) == {p.name for p in folder.glob('*.glb')}, '磁盘独立件与清单不符')
    for name, row in inv['parts'].items():
        key = str((folder / files[name]).relative_to(ROOT))
        require(row['tris'] == glb[key]['triangles'] > 0, f'{name} 装配与 glTF 三角数不一致')
        if name in parts:
            require(row['tris'] == parts[name]['tris'] and row['parent'] == parts[name]['parent'],
                    f'{name} 清单三角数或父件不符')
        require(not any(row[k] for k in (*MESH_ERRORS, 'duplicate_same_material')), f'{name} 网格异常')
    stock = sum(p['tris'] * p['instances'] for p in inv['parts'].values() if p['stock'])
    require(stock == inv['stock_tris'] == lod['levels'][0]['tris'], '原装车三角数不符')
    topology = surface['topology']
    require(not any(topology[k] for k in ('nonmanifold_edges', 'repeated_directed_edges', 'inverted')),
            '切分网格拓扑异常')
    primary = PANELS.intersection(parts)
    require(all(topology['components'].get(p) == 1 for p in primary), '主要外板缺失或存在孤岛')
    skin = surface['glb_skin']
    require(skin['area_pct'] >= 88, '曲面对应率低于 meshcheck 的缓存有效性下限')
    edges, joints = seams['edge_correspondence'], seams['seams']
    require(all(j['measured'] == j['edges'] and not j['reversed_edges'] for j in joints.values()),
            '有未测或反向板缝边')
    require(set(views['views']) == {'front', 'rear', 'top', 'side'}, '四视图不完整')
    require(set(motion['joints']) == set(motion['separate']) ==
            {p for p, q in parts.items() if not q['optional'] and q['axis']}, '关节清单不符')
    require(set(wheels['contacts']) == {'FL', 'FR', 'RL', 'RR'} and set(wheels['spin']) == {'F', 'R'},
            '车轮检查不完整')
    hits = dict(separate=sum(len(a) for a in motion['separate'].values()), together=len(motion['together']),
                wheel=sum(len(a) for a in wheels['contacts'].values()),
                caliper=sum(len(a['contacts']) for a in wheels['spin'].values()),
                mount=sum(len(a['foreign']) for a in mounts.values()), front=len(front['foreign']))
    for test, count in hits.items():
        require(count == 0, f'{test} 非安装交线记录 {count} 组')
    openings, seats = front['openings'], front['seats']
    require({k: v['mount'] for k, v in seats.items()} == spec['info']['intake_parents'] and
            set(openings) == set(seats) - {'PlateF'}, '前围安装件清单不符')
    for name, seat in seats.items():
        require(seat['mount'] == parts[name]['parent'] and
                (seat['contact_mm'] > 0 or seat['nearest_vertex_mm'] <= 1), f'{name} 安装检查异常')
    for name, op in openings.items():
        require(op['aperture_test_pixels'] > 0 and not op['blocked_pixels'] and op['blade_or_mesh_vertices'] > 0,
                f'{name} 开口或格栅异常')
        if op['style'] == 'kidney':
            require(op['vertical_blades_at_606'] == 9, f'{name} 竖叶数量异常')

    require(len(lod['levels']) == len(blender['levels']) == 3, '整车档数不符')
    levels = []
    for i, path in enumerate(assemblies):
        a, b = lod['levels'][i], blender['levels'][i]
        require(a['level'] == i and a['bytes'] == path.stat().st_size and
                a['tris'] == b['triangles'] == glb[str(path.relative_to(ROOT))]['triangles'] > 0 and
                a['objects'] == b['meshes'] and a['slots'] == b['materials'] and
                sorted(a['animations']) == sorted(b['clips']), f'LOD{i} 文件或读回数据不一致')
        require(not any(a[k] for k in MESH_ERRORS) and len(a['views']) == 6 and
                (i == 0 or a['tris'] < levels[-1]['tris']), f'LOD{i} 网格或视角异常')
        require({t['frame'] for t in b['tests']} == {0, 24, 48, 107} and
                all(max(t['max_mm'], t['max_deg']) <= .02 for t in b['tests']), f'LOD{i} 动画姿态异常')
        levels.append({k: a[k] for k in ('tris', 'objects', 'min_iou', 'max_p95_mm', 'max_normal_p95_deg')})
    samples = [t for b in blender['levels'] for t in b['tests']]
    silhouette = {k: q['silhouette'] for k, q in views['views'].items()}
    return dict(parts=len(parts), files=len(files), levels=levels, blender=blender['blender'],
        frames=len(samples), pose_max_mm=max(t['max_mm'] for t in samples),
        pose_max_deg=max(t['max_deg'] for t in samples), panels=len(primary),
        coverage_pct=skin['area_pct'], unmatched_triangles=skin['expected'] - skin['matched'],
        min_panel_pct=min(p['area_pct'] for p in skin['panels'].values()),
        samples=surface['glb_error']['samples'], dense_p95_mm={tag: surface[tag]['dense_distance_mm']['p95']
                for tag in ('glb_error', 'hood', 'rear_quarter', 'deck')},
        seam_pairs=len(joints), seam_edges=sum(j['measured'] for j in joints.values()),
        unmatched_rim_vertices={k: p['total'] - p['matched'] for k, p in edges.items() if p['matched'] < p['total']},
        gap_mm={key: fn(j['gap_mm'][key] for j in joints.values()) for key, fn in [('min', min), ('max', max)]},
        reference_iou={k: q['iou'] for k, q in silhouette.items()},
        reference_p95_mm={k: q['p95_mm'] for k, q in silhouette.items()},
        joints=len(motion['joints']), fractions=len(motion['angles']), steering_steps=len(wheels['steer_deg']),
        mounts=len(mounts), contact_records=hits, openings=len(openings), front_mounts=len(seats),
        plates=int('PlateF' in seats), pixels=sum(a['aperture_test_pixels'] for a in openings.values()),
        blocked=sum(a['blocked_pixels'] for a in openings.values()))


def totals(rows):
    counts = ('parts', 'files', 'frames', 'panels', 'samples', 'unmatched_triangles', 'seam_pairs', 'seam_edges',
              'joints', 'mounts', 'openings', 'front_mounts', 'plates', 'pixels', 'blocked')
    out = {k: sum(r[k] for r in rows) for k in counts}
    if rows:
        out.update(assemblies=sum(len(r['levels']) for r in rows),
                   min_coverage_pct=min(r['coverage_pct'] for r in rows),
                   min_panel_pct=min(r['min_panel_pct'] for r in rows),
                   unmatched_rim_vertices=sum(sum(r['unmatched_rim_vertices'].values()) for r in rows),
                   max_dense_p95_mm={k: max(r['dense_p95_mm'][k] for r in rows) for k in rows[0]['dense_p95_mm']},
                   min_reference_iou=min(min(r['reference_iou'].values()) for r in rows),
                   max_reference_p95_mm=max(max(r['reference_p95_mm'].values()) for r in rows),
                   pose_max_mm=max(r['pose_max_mm'] for r in rows), pose_max_deg=max(r['pose_max_deg'] for r in rows),
                   contact_records=sum(sum(r['contact_records'].values()) for r in rows),
                   tris_per_level=[sum(r['levels'][n]['tris'] for r in rows) for n in range(3)])
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--strict', action='store_true', help='有异常、缺报或报告早于模型时返回非零状态')
    args = parser.parse_args()
    issues = dict(blockers=[], pending=[], older_than_model=[])
    registry = load(ROOT / 'stage3/车型档案.json')
    cars = {}
    if set(registry) != {p.parent.name for p in (MODELS / 'Cars').glob('*/car.json')}:
        issues['blockers'].append('车型档案与模型目录不符')
    glb, validator, regression = {}, {}, {}
    try:
        path = QA / 'glTF.json'
        data = load(path)
        glb = data['files']
        validator = {k: v for k, v in data.items() if k != 'files'}
        assets = {str(p.relative_to(ROOT)): p for group in ('Cars', 'Assemblies', 'Wheels')
                  for p in (MODELS / group).rglob('*.glb')}
        if set(glb) != set(assets) or len(glb) != data['count']:
            issues['blockers'].append('glTF 校验文件与模型目录不符')
        if data['errors'] or any(data[k] != sum(r[k] for r in glb.values()) for k in ('errors', 'warnings', 'infos')):
            issues['blockers'].append('glTF 校验错误或统计不一致')
        if path.stat().st_mtime_ns < max(p.stat().st_mtime_ns for p in assets.values()):
            issues['older_than_model'].append(path.name)
    except BAD_REPORT as e:
        issues['pending'].append(f'glTF {e}')
    try:
        data = load(QA / '参数回归.json')
        regression = {k: data[k] for k in ('id', 'parameter', 'edited_by_mm', 'shared_edge_shift_mm',
                                          'restored_binary_files', 'restored_differences')}
        if data['restored_differences'] or not data['restored_binary_files']:
            issues['blockers'].append('参数回归后文件未复原')
    except BAD_REPORT as e:
        issues['pending'].append(f'参数回归 {e}')
    for car, meta in registry.items():
        try:
            cars[car] = dict(model=meta['model_full'], **summarize_car(car, glb, issues))
        except BAD_REPORT as e:
            issues['pending'].append(f'{car} {e}')
    summary = dict(expected=len(registry), summarized=len(cars), **totals(list(cars.values())))
    result = dict(summary=summary, issues=issues, validator=validator, regression=regression, notes=[
        '仅汇总独立件、整车 GLB 及 Blender 已有报告。引擎读回与灯具专项另见独立报告。时间比较不能证明文件内容相同。',
        'parts 含可选件。files 另含每车前后轮组和卡钳文件。通用轮组选件仅计入 validator。',
        'panels 统计切分网格中的主要单连通外板。覆盖率按可与 GLB 逐三角匹配的主外板面积计算，改切区域可能未匹配。',
        'dense_p95_mm 对照密采样母面，reference 数据对照四视图轮廓。二者都不代表实车测量精度。最大 P95 取各组分位数最大值。',
        '板缝只统计相邻外板所共享的边。卷边未匹配点另列。极值包含三缝节点及急转角。',
        '开合及车轮检测采用离散姿态。交线记录排除预期安装接触，无法保证所有中间姿态均无干涉。',
        '前围统计安装母件在内退 5 mm 开口内的遮挡，正投影 1 mm 每像素。外观和车型特征仍需对照参考图。'
    ], cars=cars)
    (QA / '总览.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(summary, issues)
    return int(args.strict and any(issues.values()))


if __name__ == '__main__':
    raise SystemExit(main())
