"""独立读回整批 SAM1，逐件对照 GLB 和 cars.json。--log 全量日志 [--log 增量日志]。"""
import argparse
import json
from pathlib import Path
import re
import struct
import zlib

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

import carglb

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / 'Models'
EXPORT = ROOT / 'stage3/export'
CONTENT = ROOT / 'SpeedAwakening/Content'
REPORT = ROOT / 'stage3/验收/引擎读回.json'
POP = {'ae86', 'fd3s', 'nsx', 'f40'}


def check(ok, label):
    if not ok:
        raise ValueError(label)


def inventory(actual, expected, label):
    a, b = set(actual), set(expected)
    check(a == b and len(a) == len(actual) and len(b) == len(expected),
          f'{label} 缺失 {sorted(b-a)} 多余 {sorted(a-b)} 重名 {len(actual)-len(a)}/{len(expected)-len(b)}')


def read_json(path):
    return json.loads(path.read_text(encoding='utf8'))


def sam(path, registry, revision=None):
    data = path.read_bytes()
    offset = 0

    def header(fmt):
        nonlocal offset
        fields = struct.unpack_from(fmt, data, offset)
        offset += struct.calcsize(fmt)
        return fields[0].rstrip(b'\0').decode('ascii'), *fields[1:]

    def array(n, cols, dtype='<f4'):
        nonlocal offset
        values = np.frombuffer(data, dtype, n*cols, offset).reshape(n, cols)
        offset += values.nbytes
        return values

    magic, count = header('<4si')
    check(magic == 'SAM1' and count > 0, path)
    meshes = {}
    for _ in range(count):
        start = offset
        name, collision, nanite, nsec = header('<48siii')
        check(name and name not in registry and nsec > 0, f'{path} {name} 网格名或材质数')
        check(collision == 0 and nanite == int(not name.startswith('KG_')), name+' 碰撞或 Nanite')
        sections = meshes[name] = {}
        issues = {}
        for _ in range(nsec):
            m, nv, nf = header('<48sii')
            label = name+' '+m
            check(m and m not in sections and nv > 0 and nf > 0, label+' 分段')
            v, n, u = array(nv, 3), array(nv, 3), array(nv, 2)
            c, f = array(nv, 4, 'u1'), array(nf, 3, '<i4')
            check(all(np.isfinite(x).all() for x in (v,n,u)), label+' 非有限值')
            check(np.max(np.abs((n*n).sum(axis=1)-1)) < 1e-5, label+' 法线')
            check(f.min() >= 0 and f.max() < nv, label+' 索引越界')
            # UE 构建使用 bRemoveDegenerates。以厘米 float32 的实际位置判断，
            # 源 GLB 局部坐标有效的极窄边换到车轴中心后仍可能塌缩。
            a,b,d = v.astype(float)[f].transpose(1,0,2)
            zero = (np.cross(b-a,d-a) == 0).all(axis=1)
            short = np.logical_or.reduce([(np.abs(x-y) <= 2e-5).all(axis=1)
                                          for x,y in ((a,b),(b,d),(d,a))])
            if (zero|short).any():
                issues[m] = dict(zero_area=int(zero.sum()), short_edge=int(short.sum()),
                                 affected=int((zero|short).sum()))
            sections[m] = (v,n,u,f,c)
        registry[name] = dict(file=path.name, geometry=issues, tris=sum(len(x[3]) for x in sections.values()),
                              sections=nsec, nanite=nanite, boxes=int(name.startswith('T_car_')))
        if revision is not None:
            registry[name]['crc'] = zlib.crc32(memoryview(data)[start:offset], revision)
    check(offset == len(data), str(path)+' 尾部数据')
    return meshes


def material(m, k):
    return 'CarBody_'+k if m == 'CarBody' else m


def compare(meshes, name, rows, k, xo=0):
    """逐材质逐顶点比对。按 SAM1 的目标精度验证，包括 UV、发光量和三角形顺序。"""
    sections = meshes[name]
    inventory(sections, [material(x[0], k) for x in rows], name)
    for m,v,n,u,f,c in rows:
        expected = ((v-[xo,0,0])*[100,-100,100], n*[1,-1,1], u, f, c.clip(0,1)*255)
        for field, a, b in zip(('位置','法线','UV','索引','颜色'), sections[material(m,k)], expected):
            check(np.array_equal(a, b.astype(a.dtype)), f'{name} {m} {field}')


def light(rows, mat):
    # 用二进制里的发光面重心反算引擎的布光坐标。
    v,_,_,f,_ = rows[mat]
    t = v[f]*[.01,-.01,.01]
    t = t[t[:,:,1].mean(axis=1) > .075]
    w = np.linalg.norm(np.cross(t[:,1]-t[:,0], t[:,2]-t[:,0]), axis=1)
    check(w.sum() > 0, mat+' 无发光面')
    return np.average(t.mean(axis=1), weights=w, axis=0)


def raised(v, hinge):
    rot = Rotation.from_rotvec(np.deg2rad(hinge['deg'])*np.asarray(hinge['axis']))
    return rot.apply(v-hinge['p'])+hinge['p']


def traffic(k, meshes, spec, xo, hinge):
    """审阅 GLB 按 PBR 重新分组。逐材质匹配有序三角形，保留左右轮绕序和跳灯旋转。"""
    groups = carglb.read(MODELS/f'Assemblies/{k}_LOD2.glb', grouped=True)
    parts = {p for p,s in spec.items() if not s['optional'] and p not in ('Engine','Interior')}
    inventory(groups, parts | {'WheelFL','WheelFR','WheelRL','WheelRR'}, k+' LOD2')
    worst = 0.
    counts = {}
    for suffix in (('', '_up') if hinge else ('',)):
        name = 'T_car_'+k+suffix
        ref = {}
        for part, rows in groups.items():
            for m,v,_,_,f,_ in rows:
                v = v-[xo,0,0]
                if suffix and part == 'PopUp':
                    v = raised(v, hinge)
                ref.setdefault(material(m,k), []).append(v[f].reshape(-1,9))
        inventory(meshes[name], ref, name)
        counts[name] = 0
        for m,(v,n,u,f,c) in meshes[name].items():
            a = np.vstack(ref[m])
            b = (v*[.01,-.01,.01])[f].reshape(-1,9)
            check(len(a) == len(b), f'{name} {m} 面数 {len(a)} / {len(b)}')
            dist, idx = cKDTree(a).query(b, p=np.inf)
            error = float(dist.max())
            check(error < 2e-6, f'{name} {m} 三角形偏差 {error} m')
            check(np.bincount(idx, minlength=len(a)).min() == 1, name+' '+m+' 三角形未一一对应')
            worst = max(worst, error)
            counts[name] += len(f)
    if k == 'santana':
        base, taxi = meshes[name], meshes['T_car_taxi']
        inventory(taxi, set(base)|{'TaxiGlow'}, '出租车')
        for m, arrays in base.items():
            for a,b in zip(arrays, taxi[m]):
                check(np.array_equal(a,b[:len(a)]), '出租车基础网格 '+m)
        check(len(taxi['TaxiGlow'][3]) == 12 and len(taxi['CarPart'][3]) == len(base['CarPart'][3])+12,
              '出租车顶灯或底座')
        counts['T_car_taxi'] = counts[name]+24
    return counts, round(worst*1000, 7)


def car(record, registry, revision=None):
    k = record['id']
    root = MODELS/'Cars'/k
    source = read_json(root/'car.json')
    meshes = sam(EXPORT/(k+'.bin'), registry, revision)
    info = source['info']
    xo = sum(info['wx'])/2
    check(source['id'] == k and record['xo'] == xo and
          all(record[d] == info[d] for d in 'LWH'), k+' 车辆尺寸或轴心')
    spec = {p['name']:p for p in source['parts']}
    inventory(record['parts'], [p['name'] for p in source['parts']], k+' 零件')
    inventory(record['explode'], spec, k+' 爆炸图')
    offsets = np.asarray(list(record['explode'].values()))
    check(offsets.shape == (len(spec),3) and np.isfinite(offsets).all(), k+' 爆炸图坐标')
    links = {p:s['parent'] for p,s in spec.items() if s['parent']}
    check(record['links'] == [dict(child=p,parent=t) for p,t in links.items()], k+' 父子关系')
    for p in links:
        seen = set()
        while p in links:
            check(p not in seen and links[p] in spec, k+' 无效父级 '+p)
            seen.add(p)
            p = links[p]
    fascia = {p:links[p] for p in spec if p.startswith(('Grille','Duct','Intake','Intercooler','PlateF'))}
    check(fascia and fascia == info['intake_parents'], k+' 前围挂接')
    if k == 'e46gtr':
        check(fascia.get('GrilleL') == fascia.get('GrilleR') == 'Hood', k+' 双肾格栅挂接')
    hinges = {h['name']:h for h in record['hinges']}
    inventory([h['name'] for h in record['hinges']], [p for p,s in spec.items() if s['axis']], k+' 铰链')
    expected = []
    tris = 0
    for p,s in spec.items():
        if p in hinges:
            h = hinges[p]
            check(h['axis'] == s['axis'] and h['deg'] == s['open_deg'] and
                  np.array_equal(h['p'], np.array(s['pivot'])-[xo,0,0]), k+' 铰链 '+p)
        rows = carglb.read(root/s['file'])
        size = sum(len(r[4]) for r in rows)
        check(size == s['tris'] and size > 0, k+' 面数 '+p)
        tris += size
        for prefix in ('K','KG'):
            batch = [x for x in rows if (x[0] in ('CarGlass','CarLens')) == (prefix=='KG')]
            if batch:
                name = f'{prefix}_{k}_{p}'
                compare(meshes, name, batch, k, xo)
                expected.append(name)
    inventory(record['part_meshes'], expected, k+' 载荷')
    check(record['tris'] == tris, k+' 总面数')
    check(len(record['wheels']) == len(source['wheels']) == 2, k+' 车轴数')
    for i,ax in enumerate('FR'):
        w, rt = source['wheels'][i], record['wheels'][i]
        check(w['axle'] == ax and w['x'] == info['wx'][1-i] and rt['x'] == w['x']-xo and
              all(rt[d] == w[d] > 0 for d in ('r','w','y','bump_m')), k+' 轮位 '+ax)
        for prefix, field in [('KW','file'),('KB','caliper')]:
            name = f'{prefix}_{k}_{ax}'
            compare(meshes, name, carglb.read(root/w[field]), k)
            expected.append(name)
    hinge = hinges.get('PopUp')
    check(bool(hinge) == (k in POP), k+' 跳灯配置')
    head = light(meshes['K_'+k+('_PopUp' if hinge else '_LampF')], 'CarLampH')
    tail = light(meshes['K_'+k+'_LampR'], 'CarLampT')
    pop = [record[d] for d in ('popx','popz','pop')]
    if hinge:
        head = raised(head, hinge)
        check(pop == [hinge['p'][0],hinge['p'][2],-hinge['deg']], k+' 跳灯轴')
    else:
        check(pop == [0,0,0], k+' 固定大灯')
    delta = float(np.max(np.abs(np.array([head,tail])-[record['head'],record['tail']])))
    check(delta < 1e-5 and head[0] > 0 > tail[0], f'{k} 灯位偏差 {delta} m')
    counts, worst = traffic(k, meshes, spec, xo, hinge)
    inventory(meshes, expected+list(counts), k+' SAM1')
    return dict(parts=len(spec), meshes=len(meshes), triangles=tris, hinges=len(hinges),
                links=len(links), front=fascia, wheel_sets=2, lamp_max_mm=round(delta*1000,7),
                traffic=counts, traffic_max_mm=worst)


def shared(registry, revision=None):
    root = MODELS/'Wheels'
    meta = read_json(root/'wheels.json')
    files = {'KW_'+s:s+'.glb' for s in meta['styles']}
    files.update({'KB_Custom_'+ax:p for ax,p in zip('FR',meta['caliper'])})
    meshes = sam(EXPORT/'_wheels.bin', registry, revision)
    inventory(meshes, files, '通用轮组')
    for name, path in files.items():
        compare(meshes, name, carglb.read(root/path), 'e46gtr')
    return len(meshes)


def log_batches(log):
    """每个 SAM1 以 SA_CARS 烘焙行结束。忽略 LogInit 在末尾重放的摘要。"""
    txt = log.read_text(encoding='utf8', errors='replace')
    check(not re.search(r'SA_BUFFER_(MISSING|EMPTY)', txt), 'UE 缓冲缺失或为空')
    check('SA_BAKE 缺材质' not in txt, 'UE 烘焙缺材质')
    batches, pending = {}, {}
    for line in txt.splitlines():
        if 'LogInit:' in line:
            continue
        match = re.search(r'\bSA_BUFFER (\S+) (.+)', line)
        if match:
            name, fields = match.groups()
            vals = {m:int(v) for m,v in re.findall(r'(\w+)=(-?\d+)', fields)}
            check(name not in pending, name+' 重复日志')
            pending[name] = vals
        end = re.search(r'SA_CARS 烘焙 (\S+\.bin) (-?\d+)', line)
        if end:
            file, count = end.groups()
            check(len(pending) == int(count) > 0 and file not in batches, f'{log} {file} 烘焙数')
            batches[file], pending = pending, {}
    total = sum(len(rows) for rows in batches.values())
    check(not pending and total and set(re.findall(r'SA_CARS 完成 网格 (\d+)', txt)) == {str(total)},
          f'{log} 烘焙日志不完整')
    return batches


def ue(logs, registry):
    # 增量重烘只替换完整的 bin，其余文件仍需有对应轮次的读回记录。
    batches = {}
    for log in sorted(logs, key=lambda p:p.stat().st_mtime):
        for file, rows in log_batches(log).items():
            batches[file] = (log, rows)
    inventory(batches, {x['file'] for x in registry.values()}, 'UE 烘焙清单')
    entries = {}
    provenance = {}
    for file, (log, rows) in batches.items():
        check(log.stat().st_mtime >= (EXPORT/file).stat().st_mtime, f'{log} 早于 {file} 导出')
        inventory(rows, {n for n,m in registry.items() if m['file']==file}, file+' UE 缓冲')
        provenance.setdefault(log.name, []).append(file)
        entries.update(rows)
    errors = {}
    for name, want in registry.items():
        row = entries[name]
        if (row['vertices'] <= 0 or row['invalid'] or row['lod0'] != want['tris']
                or any(row[k] != want[k] for k in ('tris','sections','nanite','boxes'))):
            errors[name] = row
    assets = list((CONTENT/'Cars/Meshes').glob('*.uasset'))
    inventory([a.stem for a in assets], registry, '本地 UAsset')
    check(all(a.stat().st_size > 0 for a in assets), '存在空 UAsset')
    # 若本地仍保有 UE 增量缓存，可独立核验此次烘焙使用的网格字节，包括被跳过的网格。
    cache = CONTENT.parent/'Saved/bake_crc.txt'
    verified = None
    if cache.is_file() and all('crc' in x for x in registry.values()):
        values = dict(line.rsplit(' ',1) for line in cache.read_text().splitlines() if ' ' in line)
        stale = [name for name,x in registry.items() if str(x['crc']) != values.get(name)]
        check(not stale, f'本地 UE 缓存与 SAM1 内容不符 {stale}')
        verified = len(registry)
    return dict(logs=provenance, buffers=len(entries), assets=len(assets), mismatches=errors,
                verified_crc=verified, invalid=sum(e['invalid'] for e in entries.values()),
                lod0=sum(e['lod0'] for e in entries.values()), vertices=sum(e['vertices'] for e in entries.values()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', type=Path, action='append')
    args = parser.parse_args()
    records = read_json(CONTENT/'Data/cars.json')
    ids = [r['id'] for r in records]
    inventory(ids, [p.parent.name for p in (MODELS/'Cars').glob('*/car.json')], '车型目录')
    inventory([f.stem for f in EXPORT.glob('*.bin')], ids+['_wheels'], 'SAM1 文件')
    check(len(ids) == 15, '应有 15 车')
    registry, results = {}, {}
    revision = None
    if args.log:
        source = CONTENT.parent/'Source/SpeedAwakening/SACity.cpp'
        match = re.search(r'ImportRevision\s*=\s*bVehicleAsset\s*\?\s*(0x[0-9a-fA-F]+)', source.read_text())
        if match:
            revision = int(match.group(1),16)
    for record in records:
        results[record['id']] = car(record, registry, revision)
    custom = shared(registry, revision)
    summary = dict(cars=len(ids), meshes=len(registry), shared=custom,
                   parts=sum(r['parts'] for r in results.values()),
                   front=sum(len(r['front']) for r in results.values()),
                   traffic=sum(len(r['traffic']) for r in results.values()),
                   triangles=sum(m['tris'] for m in registry.values()))
    engine = ue(args.log, registry) if args.log else None
    issues = {n:m['geometry'] for n,m in registry.items() if m['geometry']}
    report = dict(summary=summary, geometry_issues=issues, UE=engine, cars=results)
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf8')
    print(summary, engine or '未提供 UE 日志，仅验证到 SAM1 和运行时清单')
    if issues or (engine and engine['mismatches']):
        raise SystemExit(f'存在 SAM1 或 UE 几何差异，请检查 {REPORT}。{issues}')


if __name__ == '__main__':
    main()
